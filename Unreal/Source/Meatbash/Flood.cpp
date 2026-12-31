#include "Flood.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "Simulation.h"
#include "Async/ParallelFor.h"
#include "Algo/BinarySearch.h"
#include "Engine/Texture2D.h"
#include "RHITypes.h"

namespace
{
// Keep the original 65 x 65 cells under the jet. Progressively wider
// cells beyond them carry the front along the adjoining streets.
struct FChannel {
    float Position[FFlood::N],Scale[FFlood::N],Inverse[FFlood::N];
    FChannel() {
        for(int i=0;i<FFlood::N;i++) {
            int k=i-FFlood::N/2;
            int Tail=FMath::Max(0,FMath::Abs(k)-32);
            Position[i]=FFlood::Width*(k+FMath::Sign(k)*Tail*Tail*.29f);
            Scale[i]=1+.58f*Tail;
            Inverse[i]=1.f/Scale[i];
        }
    }
    int Lane(double Distance) const {
        // The middle 65 cells are uniformly spaced. Test the original
        // half-open boundaries explicitly so exact ties stay upstream.
        if(FMath::Abs(Distance)<=32.*FFlood::Width) {
            const int i=FFlood::N/2+int(Distance/FFlood::Width);
            const double Delta=Distance-Position[i];
            return i+(Delta>.5*FFlood::Width)-(Delta<=-.5*FFlood::Width);
        }
        int lo=0,hi=FFlood::N;
        while(lo<hi) {
            int mid=(lo+hi)/2;
            if(Position[mid]+Scale[mid]*FFlood::Width*.5f<Distance) lo=mid+1;
            else hi=mid;
        }
        return lo==FFlood::N||Distance<Position[0]-Scale[0]*FFlood::Width*.5f?-1:lo;
    }
};
const FChannel Channel;
constexpr float SettleAfter=35.f;
constexpr double FullWake=.75;
double WakeWidth(double Radius);
double WakeClock(double Speed,double Radius);
constexpr double WakeSpeed=44.;
// Background breaking spray leaves room for actual impacts,
// including the film carried out by a turning log or a heel.
constexpr int ImpactSprayLimit=1740,BackgroundSprayLimit=1580;
// The spray gauge is shared by the liquid film, its returning mass
// and the volume-equivalent cross section of each free drop.
double DropDiameter(double Gauge) {return .43+.483*Gauge;}
}

void FFlood::FMeshAxis::Resolve(float Position,const FFlood* Pool,int AxisStride,bool MeasureGate)
{
    // Keep every solver knot. Reassign only subdivisions, retaining
    // the 7.6 cm reflection patch and a fixed 237 samples per axis.
    const bool InFocus=!Detail.IsEmpty()&&FMath::Abs(Position-Focus*Width)<.78f*Width;
    const auto* Tank=MeasureGate&&Pool&&!Pool->Aperture.IsEmpty()?Pool:nullptr;
    const bool Loaded=Pool&&!Pool->Bows.IsEmpty();
    const bool Cached=InFocus&&(!Tank||Refined);
    if(Cached&&(!Loaded||PressureFit)) return;
    // At a plate opening the surface can descend ten metres over
    // one pressure cell. Resolve that exposed face on both axes.
    constexpr int Rim=7;
    float Drop[2*Rim]{};
    bool Steep=false;
    if(Tank&&!Cached) for(int j=-Rim;j<Rim;++j) for(int k=-Rim;k<=Rim;++k) {
        const int a=Source+j*AxisStride+k*(AxisStride==1?N:1),b=a+AxisStride;
        if(Tank->H[a]<.04f||Tank->H[b]<.04f||Tank->Bed[a]>=1499.f||Tank->Bed[b]>=1499.f||
           Tank->Aperture[a]<=0.f||Tank->Aperture[b]<=0.f) continue;
        const float Height=FMath::Abs((Tank->H[a]+Tank->Bed[a])-(Tank->H[b]+Tank->Bed[b]));
        Drop[j+Rim]=FMath::Max(Drop[j+Rim],Height);
        Steep|=Height>3.f*Width;
    }
    // Hold the new topology while the pressure drops. Changing
    // subdivision every tick would move reflections across the crest.
    const bool Reuse=InFocus&&!Steep;
    if(Reuse&&(!Loaded||PressureFit)) return;
    if(!Reuse) {
        Refined=Steep;
        PressureFit=false;
        Focus=FMath::RoundToInt(Position/Width);
    }
    int Steps[N-1];
    float Weight[N-1];
    const auto& X=Channel.Position;
    for(int i=0;i<N-1;++i) {
        const float Radius=FMath::Abs(i+.5f-N/2);
        Steps[i]=Reuse?Sample[i+1]-Sample[i]:Radius<3?12:1;
        const float Distance=FMath::Max3(.0f,X[i]-Focus*Width,Focus*Width-X[i+1]);
        const float Local=1.f/(1.f+FMath::Square(Distance/190.f));
        const float Outlet=.34f/(1.f+FMath::Square((X[i]+X[i+1])/1720.f));
        Weight[i]=(X[i+1]-X[i])*FMath::Max(Local,Outlet);
    }
    // Split the widest projected interval first. Even a single
    // stretched street cell may span the whole width of the animal.
    if(!Reuse) for(int k=0;k<74;++k) {
        int Best=0;
        float Gap=0.f;
        for(int i=0;i<N-1;++i) {
            if((Steps[i]+1)*Width>12.f*(X[i+1]-X[i])+.01f) continue;
            if(Weight[i]>Gap*Steps[i]) {Best=i; Gap=Weight[i]/Steps[i];}
        }
        ++Steps[Best];
    }
    // Exchange one subdivision at a time inside the original tank
    // footprint, always paying for the steepest remaining interval
    // from the least useful flat one. Preserve the nozzle and stance.
    if(Steep) for(;;) {
        int Donor=INDEX_NONE,Receiver=INDEX_NONE;
        float Cost=FLT_MAX,Pitch=Width;
        for(int j=-Rim;j<Rim;++j) {
            const int i=N/2+j;
            const float Rise=Drop[j+Rim];
            if(Steps[i]<12&&Rise>Pitch*Steps[i]) {
                Receiver=i;
                Pitch=Rise/Steps[i];
            }
            if(FMath::Abs(j+.5f)<3.f||Steps[i]<=1||Rise>Width*(Steps[i]-1)||
               (Rise>Width&&Steps[i]<=3)||FMath::Max(X[i]-Focus*Width,Focus*Width-X[i+1])<=190.f) continue;
            const float Loss=Weight[i]/(Steps[i]-1);
            if(Loss<Cost) {Cost=Loss;Donor=i;}
        }
        if(Donor==INDEX_NONE||Receiver==INDEX_NONE) break;
        --Steps[Donor]; ++Steps[Receiver];
    }
    // At most one transfer per focus. Keep both samples on this span
    // through the return, even after the pressure falls or moves on.
    if(Loaded&&(!Reuse||!PressureFit)) {
        const int Component=AxisStride==1?0:1;
        int Receiver=INDEX_NONE;
        double Best=0.;
        bool Active[N-1]{};
        for(const auto& Bow:Pool->Bows) {
            if(Bow.Age<=0.||Bow.Radius<=0.||Bow.Pressure*Bow.Radius<FullWake*WakeWidth(Bow.Radius)) continue;
            const double Speed=FMath::Sqrt(Pool->Gravity*Bow.Radius/PI);
            const double Sigma=WakeWidth(Bow.Radius)+.18*Bow.Age*Speed;
            const double Head=Bow.Pressure*Bow.Radius/Sigma*
                (1.-FMath::SmoothStep(.72,1.04,Bow.Age*WakeClock(Speed,Bow.Radius)));
            if(Head<FullWake) continue;
            const double Centre=Bow.Point[Component];
            int i=Channel.Lane(Centre);
            if(i<0) continue;
            if(Centre<X[i]) --i;
            if(i<0||i>=N-1) continue;
            Active[i]=true;
            if(i>0) Active[i-1]=true;
            if(i+1<N-1) Active[i+1]=true;
            // Use the same three-sample limit as the wake normal.
            // Ignore crests which two more spans still cannot resolve.
            const double Turns=FMath::Sqrt(6.)*FMath::Abs(Bow.Axis[Component])*(X[i+1]-X[i])/Sigma;
            constexpr double Limit=2.*UE_DOUBLE_PI/3.;
            if(Turns<=Steps[i]*Limit||Turns>(Steps[i]+2)*Limit||
               (Steps[i]+2)*Width>12.f*(X[i+1]-X[i])+.01f) continue;
            const double Need=Head*Weight[i]/Steps[i];
            if(Need>Best) {Best=Need;Receiver=i;}
        }
        // Borrow an adjacent pair to keep the diagonal pattern on
        // intervening quads intact. Protect the tank, stance and waves.
        int Donor=INDEX_NONE;
        float Cost=FLT_MAX;
        auto CanLend=[&](int i) {
            return Steps[i]>1&&!Active[i]&&FMath::Abs(i+.5f-N/2)>=Rim&&
                FMath::Max(X[i]-Focus*Width,Focus*Width-X[i+1])>190.f;
        };
        if(Receiver!=INDEX_NONE) for(int i=0;i<N-2;++i) {
            if(!CanLend(i)||!CanLend(i+1)) continue;
            const float Loss=Weight[i]/(Steps[i]-1)+Weight[i+1]/(Steps[i+1]-1);
            if(Loss<Cost) {Cost=Loss;Donor=i;}
        }
        if(Donor!=INDEX_NONE) {
            --Steps[Donor]; --Steps[Donor+1]; Steps[Receiver]+=2;
            PressureFit=true;
        } else if(Reuse) return;
    }
    Detail.Reset(237);
    for(int i=0;i<N-1;++i) {
        Sample[i]=Detail.Num();
        for(int j=0;j<Steps[i];j++) {
            const float T=float(j)/Steps[i];
            Detail.Add({i,T,FMath::Lerp(X[i],X[i+1],T)});
        }
    }
    Sample[N-1]=Detail.Num();
    Detail.Add({N-2,1,X[N-1]});
}

void FFlood::Extend(FStreet& S)
{
    // Old cells retain their exact size, water depth and position.
    constexpr int Pad=(N-65)/2;
    auto Expand=[](TArray<float>& Field) {
        TArray<float> Old=MoveTemp(Field);
        Field.Init(0,Cells);
        for(int y=0;y<65;y++)
            FMemory::Memcpy(Field.GetData()+(y+Pad)*N+Pad,Old.GetData()+65*y,sizeof(float)*65);
    };
    Expand(H);Expand(Qx);Expand(Qy);Expand(Bed);
    SampleBed(S,Pad);
}

void FFlood::SampleBed(FStreet& S,int Pad)
{
    // The street stays fixed until all rows return. Every sweep owns
    // its hit buffer and ignore list and uses the same scene read lock
    // as a game-thread query, including in the fixed physics tick.
    const double Begin=FPlatformTime::Seconds();
    ParallelFor(TEXT("WaterBed"),N,1,[this,&S,Pad](int Y) {
        FTaskTagScope Scope(ETaskTag::EParallelGameThread);
        for(int X=0;X<N;X++) {
            if(Pad&&X>=Pad&&X<N-Pad&&Y>=Pad&&Y<N-Pad) continue;
            const int i=Y*N+X;
            Bed[i]=Ground(S,i);
        }
    });
    if(S.Stress||S.SurgeRun) UE_LOG(LogTemp,Display,TEXT("Water bed frame=%d pad=%d ms=%.4f"),
        S.Frame,Pad,(FPlatformTime::Seconds()-Begin)*1000.);
}

// A street can change between the release and the next step. Queue
// cells only where a ground-level member was added, removed or unpinned.
void FFlood::Invalidate(const FBox& Bounds)
{
    if(Bounds.Min.Z>223.||Bounds.Max.Z<-120.||H.IsEmpty()) return;
    const V Min=Bounds.Min-Origin-V(42.),Max=Bounds.Max-Origin+V(42.);
    if(Min.X<=3.*Width&&Max.X>=-3.*Width&&Min.Y<=3.*Width&&Max.Y>=-3.*Width) JetScreen.Reset();
    const float Limit=Channel.Position[N-1]+Width*.5f*Channel.Scale[N-1];
    if(Max.X<-Limit||Min.X>Limit||Max.Y<-Limit||Min.Y>Limit) return;
    auto Lane=[&](double D) {
        const int K=Channel.Lane(D);
        return K<0?(D<0?0:N-1):K;
    };
    const int X=Lane(Max.X),Y=Lane(Max.Y);
    for(int y=Lane(Min.Y);y<=Y;y++) for(int x=Lane(Min.X);x<=X;x++)
        ChangedBed.Add(x+y*N);
}

// The landing fan and the bed share the same fixed obstacles.
static bool FloodBarrier(FStreet& S,int i,V From,V To,const FCollisionShape& Probe,FHitResult& Hit)
{
    FCollisionQueryParams Query;
    while(S.World->SweepSingleByChannel(Hit,From,To,FQuat::Identity,ECC_Visibility,Probe,Query)) {
        auto* Object=Hit.GetComponent();
        if(!Object) break;
        // A 39 cm probe treats a thin pole as a wall across an entire
        // street cell. Sample pavement and resolve the mast separately.
        if(Object==S.LampMasts||S.SignalParts.Contains({Object,Hit.Item})) {
            Query.AddIgnoredComponent(Object);
            continue;
        }
        // A running pedestrian is kinematic until the current knocks
        // them over. A swept capsule can otherwise leave a permanent
        // dam at its old position, even after the street is clear.
        if(Object->IsA<UCapsuleComponent>()) {
            const int Walker=S.Crowd.IndexOfByPredicate([Object](const FPedestrian& Person){return Person.Body==Object;});
            if(Walker!=INDEX_NONE) {
                if(S.SurgeRun&&!S.ProfileRun&&FParse::Param(FCommandLine::Get(),TEXT("WaterSight")))
                    UE_LOG(LogTemp,Display,TEXT("Water walker %d cell %d %d capsule %d excluded bed %.1f"),
                        S.Frame-48,i%FFlood::N-FFlood::N/2,i/FFlood::N-FFlood::N/2,Walker,Hit.bStartPenetrating?1500.:Hit.ImpactPoint.Z);
                Query.AddIgnoredComponent(Object);
                continue;
            }
        }
        if(!Object->IsSimulatingPhysics()&&Object!=S.Player.Body&&Object!=S.Rival.Body&&Object!=S.Scout.Body)
            return true;
        Query.AddIgnoredComponent(Object);
    }
    return false;
}

float FFlood::Ground(FStreet& S,int i) const
{
    const V Base=AtCell(i);
    FHitResult Hit;
    if(!FloodBarrier(S,i,Base+Up*203.,Base-Up*120.,FCollisionShape::MakeSphere(39.f),Hit)) return -100.f;
    return Hit.bStartPenetrating?1500.f:float(Hit.ImpactPoint.Z);
}

// Keep the saved field as a concentration. Mix by depth whenever
// water enters outside the flow solver (springs, steps and wakes).
static void AddDepth(FFlood& Wave,int Cell,double Depth,int SourceCell=INDEX_NONE,double Aeration=0.)
{
    const double Old=Wave.H[Cell];
    Wave.H[Cell]+=Depth;
    if(Depth<=0.) return;
    auto Mix=[&](TArray<float>& Field,double Air) {
        if(Field.IsEmpty()) return;
        const double Incoming=SourceCell==INDEX_NONE?0.:Field[SourceCell];
        const double Carried=Incoming+(1.-Incoming)*Air;
        Field[Cell]=float((Old*Field[Cell]+Depth*Carried)/(Old+Depth));
    };
    Mix(Wave.Dye,0.);
    // An internal transfer carries its existing air too. The split
    // can entrain new bubbles only in the clear part of the parcel.
    if(SourceCell!=INDEX_NONE) Mix(Wave.Froth,Aeration);
}

void FFlood::RefreshBed(FStreet& S)
{
    // A flat landing cell can be behind a standing pane. Trace once
    // at the top of the bed probe, above the sill and below the lintel.
    // Rebuild on local edits or load. The pipe itself stays open.
    if(Remaining>0.f&&!JetScreen.IsSet()) {
        uint64 Mask=0;
        const V Top=Up*203.;
        for(int j=0;j<49;j++) {
            const int Cell=Source+j%7-3+(j/7-3)*N;
            FHitResult Hit;
            if(Cell!=Source&&FloodBarrier(S,Cell,Origin+Top,AtCell(Cell)+Top,FCollisionShape(),Hit))
                Mask|=uint64(1)<<j;
        }
        JetScreen=Mask;
    }
    if(ChangedBed.IsEmpty()) return;
    // A road cut can replace a full tile. Query the changed columns
    // under the same read-only scene contract as SampleBed. Commit in
    // the original order before displacing any water into neighbours.
    struct FBedSample {int Cell;float Height;};
    constexpr int Batch=8;
    TArray<FBedSample,TInlineAllocator<2*Batch>> Samples;
    Samples.Reserve(ChangedBed.Num());
    const bool Tank=Origin.Equals(FStreet::Waterworks(),1.);
    bool Rim=false;
    for(int i:ChangedBed) {
        if(Tank) {
            const double R=V::DistSquared2D(AtCell(i),Origin);
            if(R<653.*653.&&R>523.*523.) {Rim=true;continue;}
        }
        Samples.Add({i,0.f});
    }
    auto ReadColumns=[&](int Begin,int End) {
        for(int k=Begin;k<End;k++) Samples[k].Height=Ground(S,Samples[k].Cell);
    };
    if(Samples.Num()<=2*Batch) ReadColumns(0,Samples.Num());
    else ParallelFor(TEXT("WaterBedRefresh"),FMath::DivideAndRoundUp(Samples.Num(),Batch),1,[&](int Group) {
        FTaskTagScope Scope(ETaskTag::EParallelGameThread);
        ReadColumns(Group*Batch,FMath::Min((Group+1)*Batch,Samples.Num()));
    });
    for(const auto& [i,Height]:Samples) {
        if(FMath::Abs(Height-Bed[i])<.1f) continue;
        Bed[i]=Height;
        Runoff=3.f;
    }
    if(Rim) {VesselWall(S);Runoff=3.f;}
    // An opened distant building can replace the original envelope with
    // actual walls in a wet cell. Hand its contents to the lowest neighbour.
    for(int i:ChangedBed) if(Bed[i]>=1499.f&&H[i]>0) {
        int Drain=INDEX_NONE;
        for(int j:{i-1,i+1,i-N,i+N}) {
            if(j<0||j>=Cells||FMath::Abs(j%N-i%N)>1||Bed[j]>=1499.f) continue;
            if(Drain<0||Bed[j]+H[j]<Bed[Drain]+H[Drain]) Drain=j;
        }
        if(Drain>=0) {
            const float Fraction=(Channel.Scale[i%N]*Channel.Scale[i/N])/(Channel.Scale[Drain%N]*Channel.Scale[Drain/N]);
            AddDepth(*this,Drain,H[i]*Fraction,i);Qx[Drain]+=Qx[i]*Fraction;Qy[Drain]+=Qy[i]*Fraction;
            H[i]=Qx[i]=Qy[i]=0;
            if(!Dye.IsEmpty()) Dye[i]=0.f;
            if(!Froth.IsEmpty()) Froth[i]=0.f;
        }
    }
    ChangedBed.Reset();
}

V FFlood::AtCell(int I) const
{
    return Origin+V(Channel.Position[I%N],Channel.Position[I/N],0);
}

int FFlood::CellAt(V At) const
{
    V D=At-Origin;
    int X=Channel.Lane(D.X),Y=Channel.Lane(D.Y);
    return X>=0&&X<N&&Y>=0&&Y<N?X+N*Y:INDEX_NONE;
}

double FFlood::WaterCellArea(int Cell)
{
    return double(Width)*Width*Channel.Scale[Cell%N]*Channel.Scale[Cell/N];
}

double FFlood::Volume() const
{
    double Sum=Remaining;
    for(int i=0;i<Cells;i++) Sum+=H[i]*Channel.Scale[i%N]*Channel.Scale[i/N];
    return Sum*Width*Width;
}

float FFlood::Depth(V At) const
{
    int Id=CellAt(At);
    return Id>=0?H[Id]:0;
}

void FFlood::Open(FStreet& S,V Point,float Reservoir)
{
    Gravity=S.Tune.Gravity;
    Origin=Point; Origin.Z=0;
    CutFilms.Reset();
    SwellRun.Reset();
    Seconds=0.f;
    Remaining=Reservoir/(Width*Width);
    H.Init(0,Cells); Qx=H; Qy=H; Bed=H;
    SampleBed(S,0);
    if(Reservoir>300.e6f) {
        // Each interior cell has the same plan area. Tapering its
        // depth at the rim creates a pressure drop inside sealed steel.
        // The circular wall and first mesh use the true bore separately.
        int WetBins=0;
        for(int i=0;i<Cells;i++) {
            if(V::DistSquared2D(AtCell(i),Origin)>523.*523.) continue;
            Bed[i]=0;
            H[i]=1.f;
            ++WetBins;
        }
        const float ColumnDepth=Remaining/WetBins;
        for(float& Level:H) Level*=ColumnDepth;
        Remaining=0;
        VesselWall(S);
        // A strike can release the plates after this tick's water
        // solve. Publish the contents when the first seam opens.
        SurfaceDirty=true;
    } else {
        Bed[Source]=9;
        JetScreen.Reset();
        RefreshBed(S);
    }
    S.Dirty=true;
    UE_LOG(LogTemp,Display,TEXT("Water released at %.0f %.0f with %.2f cubic metres"),Point.X,Point.Y,Volume()*1e-6);
}

void FFlood::Spill(V Puddle,V Speed,double Water)
{
    const int Centre=CellAt(Puddle);
    if(Centre<0) return;
    Seconds=0;
    SwellRun.Reset();
    UntilDraw=0;
    if(Froth.IsEmpty()) Froth.Init(0,Cells);
    double Sum=0;
    auto Walk=[&](auto Action) {
        for(int x=-3;x<=3;x++) for(int y=-3;y<=3;y++) {
            int k=Centre+x+N*y;
            if(k<0||k>=Cells||FMath::Abs(k%N-Centre%N)>3||Bed[k]>310) continue;
            Action(k,FMath::Exp(-.42*(x*x+y*y)));
        }
    };
    Walk([&](int k,double f){Sum+=f;});
    if(!Sum) {Bed[Centre]=0;Sum=1;}
    Walk([&](int k,double f){
        double Add=Water*f/(Sum*Width*Width*Channel.Scale[k%N]*Channel.Scale[k/N]);
        V Out=Flat(Speed)*.42+Dir(AtCell(k)-Puddle)*FMath::Clamp(FMath::Abs(Speed.Z),180.,912.);
        AddDepth(*this,k,Add);
        Qx[k]+=Add*Out.X;Qy[k]+=Add*Out.Y;
        Froth[k]=1;
    });
}

void FFlood::VesselWall(const FStreet& S)
{
    // Resolve the thin, curved vessel at cell centres. Cover a full
    // cell so no diagonal gap leaks water through an intact plate.
    for(int y=-7;y<=7;y++) for(int x=-7;x<=7;x++) {
        int i=Source+x+y*N;
        double Radius=V::Dist2D(AtCell(i),Origin);
        if(Radius>523&&Radius<653) Bed[i]=0;
    }
    for(const auto& [M,Part]:S.Parts) if(Part.Kind==FPart::Prop&&Part.Finish==TEXT("cisternPlate")) {
        // The standing courses cover their actual arc. The annulus
        // is already wider than a cell, so no cardinal flux can jump
        // the shell. Lateral padding closed open slots at both sides
        // of a breach even after the loose courses had moved away.
        const double Half=PI/20.*Part.Size.Y/170.;
        const double Edge=FMath::Tan(Half);
        for(int y=-7;y<=7;y++) for(int x=-7;x<=7;x++) {
            const int i=Source+x+y*N;
            const V D=Part.Angle.UnrotateVector(AtCell(i)-Origin);
            const double Radius=D.Size2D();
            if(Radius<=523||Radius>=653) continue;
            if(FMath::Abs(D.Y)<=Edge*D.X) Bed[i]=1500;
        }
    }
}

// A broken weld does not instantly remove the steel. Sample the water
// column at each cell on the outside of the rim. Use the actual poses
// of the detached courses to measure how much water can pass through.
void FFlood::MeasureBreach(const FStreet& S,float Dt)
{
    Aperture.Reset();
    if(!Origin.Equals(FStreet::Waterworks(),1.)) return;
    struct FCourse {FQuat Turn; V Centre,Half,Lift;};
    TArray<FCourse,TInlineAllocator<32>> Panels;
    TArray<V,TInlineAllocator<16>> FixedArcs;
    constexpr double Radius=533.,Seat=8.,Crown=1112.;
    for(const auto& [M,Part]:S.Parts) if(Part.Finish==TEXT("cisternPlate")) {
        if(Part.Kind==FPart::Prop) {
            // The centre of a street cell can be open while one of
            // its outer probes still falls behind a standing plate.
            FixedArcs.Add(Part.Angle.Vector()/FMath::Cos(PI/20.*Part.Size.Y/170.));
            continue;
        }
        if(Part.Kind!=FPart::Loose) continue;
        const auto& Bounds=M->Bounds;
        if(FMath::Abs(V::Dist2D(Bounds.Origin,Origin)-Radius)>Bounds.SphereRadius+Width) continue;
        const auto& Frame=M->GetComponentTransform();
        const auto Local=M->CalcBounds(FTransform::Identity);
        Panels.Add({Frame.GetRotation(),Frame.TransformPosition(Local.Origin),
            Local.BoxExtent*Frame.GetScale3D().GetAbs(),Frame.InverseTransformVectorNoScale(Up)});
    }
    if(Panels.IsEmpty()) return;
    Aperture.Init(1.f,Cells);
    auto Head=[&](int k) {return Bed[k]<1499.f&&H[k]>.01f?Bed[k]+H[k]:0.f;};
    TArray<FVector2D,TInlineAllocator<12>> Covered;
    // The shallow-water solver commits the mass flux. Resolve the
    // escaping films in the actual vertical slits, before the head
    // has fallen into a single height field. Use the same clear spans
    // and pressure integral as the aperture calculation below.
    struct FSlot {V At,Out;double TotalHead,End,Bottom,Top;};
    // Leave room for gravity and launch slope in the half-cell plate
    // sensor. Even the top strand needs at least 80 cm of head.
    constexpr double Margin=12.;
    TArray<FSlot,TInlineAllocator<64>> Slots;
    double Flow=0.;
    for(int y=-7;y<=7;y++) for(int x=-7;x<=7;x++) {
        const int i=Source+y*N+x;
        const V Offset=AtCell(i)-Origin;
        const double Distance=Offset.Size2D();
        if(Distance<=523.||Distance>=CourseLimit||Bed[i]>1400.) continue;
        const V Axis=Dir(Offset),Rim=Origin+Axis*Radius;
        const double Level=FMath::Min(Crown,double(FMath::Max3(Head(i),
            Head(CellAt(Rim-Axis*Width)),Head(CellAt(Rim+Axis*Width)))));
        if(Level<=Seat) continue;
        // The outflow speed is proportional to sqrt(head). Integrate
        // over the submerged steel only, even after the initial surge.
        auto Above=[&](double Z) {
            const double HeadFraction=(Level-Z)/(Level-Seat);
            return HeadFraction*FMath::Sqrt(HeadFraction);
        };
        // The rim current can keep a draining gate open. Only
        // motion already entering the slot can add to its head.
        auto NormalSpeed=[&](int k) {
            return H[k]>.01f?FMath::Max(.0,(Qx[k]*Axis.X+Qy[k]*Axis.Y)/H[k]):0.;
        };
        const double Outward=NormalSpeed(i);
        const double DriveHead=Gravity>0.f?Outward*Outward/(2.*Gravity):0.;
        double Blocked=0.;
        for(int a=-1;a<=1;a++) {
            const V At=Rim+(Up^Axis)*(a*Width/3.);
            Covered.Reset();
            for(const auto& Panel:Panels) {
                const V D=Panel.Turn.UnrotateVector(At-Panel.Centre);
                const V Run=Panel.Turn.UnrotateVector(Axis);
                const V Extent=Panel.Half,Lift=Panel.Lift;
                double Low=Seat,High=Level;
                auto Clip=[&](double Gap,double Slope,double Span) {
                    if(FMath::Abs(Slope)<1.e-10) return FMath::Abs(Gap)<=Span;
                    const double Mid=-Gap/Slope,Reach=Span/FMath::Abs(Slope);
                    Low=FMath::Max(Low,Mid-Reach);
                    High=FMath::Min(High,Mid+Reach);
                    return High>Low;
                };
                // A radial segment of one cell crosses an oriented box
                // where all its slab intervals overlap. Test each slab
                // against the segment and each other in height space.
                for(int j=0;j<3;j++) {
                    const int k=(j+1)%3;
                    if(!Clip(D[j],Lift[j],Extent[j]+.5*Width*FMath::Abs(Run[j]))||
                       !Clip(D[j]*Run[k]-D[k]*Run[j],Lift[j]*Run[k]-Lift[k]*Run[j],
                            Extent[j]*FMath::Abs(Run[k])+Extent[k]*FMath::Abs(Run[j]))) break;
                    if(j==2) Covered.Emplace(Low,High);
                }
            }
            Covered.Sort([](const FVector2D& A,const FVector2D& B){return A.X<B.X;});
            const int Intake=CellAt(At-Axis*Width);
            const double Inside=Head(Intake);
            // A dry bed can itself cover the outlet. A sealed cell
            // has no water head but is not a free-air receiver.
            const int Receiver=CellAt(At+Axis*Width);
            double Outside=Bed[Receiver]+H[Receiver];
            // Within one cell width the ray crosses at most one X and
            // one Y boundary. When it crosses both, the nearer boundary
            // decides which bed the water must pass over first.
            const int Mouth=CellAt(At);
            if(Mouth%N!=Receiver%N&&Mouth/N!=Receiver/N) {
                const V Delta=AtCell(Mouth)-At;
                const double ToX=.5*Width+Delta.X*FMath::Sign(Axis.X);
                const double ToY=.5*Width+Delta.Y*FMath::Sign(Axis.Y);
                const bool CrossX=ToX*FMath::Abs(Axis.Y)<ToY*FMath::Abs(Axis.X);
                const int Between=CrossX?Mouth/N*N+Receiver%N:Receiver/N*N+Mouth%N;
                Outside=FMath::Max(Outside,double(Bed[Between]));
            }
            auto Opening=[&](double Low,double High) {
                if(Dt<=0.f||Inside-Outside+DriveHead<2.*Width) return;
                Low=FMath::Max(Low,Outside)+Margin;
                High=FMath::Min(High-Margin,Inside-80.);
                if(High-Low<6.) return;
                const V Bearing=Dir(At-Origin);
                for(const V& Fixed:FixedArcs) if((Fixed|Bearing)>=1.) return;
                // The upstream pressure and normal speed refer to
                // the same parcel. Never add the downstream gain again
                // or convert a cross-current into outward momentum.
                // Keep both the wet interval and the tank head limit.
                const double Carried=FMath::Min3(Outward,NormalSpeed(Intake),NormalSpeed(Mouth));
                const double Reserve=FMath::Max(.0,Crown-Inside);
                const double Total=Inside+(Gravity>0.f?FMath::Min(Reserve,Carried*Carried/(2.*Gravity)):0.);
                const double Start=Total-Low,Stop=Total-High;
                const double From=Start*FMath::Sqrt(Start),To=Stop*FMath::Sqrt(Stop);
                Flow+=From-To;
                Slots.Add({At,Axis,Total,Flow,Low,High});
            };
            double Top=Seat;
            for(const auto& Band:Covered) if(Band.Y>Top) {
                if(Band.X>Top) Opening(Top,Band.X);
                Blocked+=Above(FMath::Max(Top,Band.X))-Above(Band.Y);
                Top=Band.Y;
            }
            if(Level>Top) Opening(Top,Level);
        }
        Aperture[i]=float(FMath::Clamp(1.-Blocked/3.,0.,1.));
    }
    auto FeedMask=[](const FBreaker& Lip,const FSlot& Slot) {
        uint16 Fed=0;
        for(int x=0;x<FBreaker::Bands;++x) {
            const double Z=Lip.Foot.Z+Lip.HalfHeight*(2.*x/(FBreaker::Bands-1)-1.);
            if(Z>=Slot.Bottom-.001&&Z<=Slot.Top+.001) Fed|=uint16(1u<<x);
        }
        return Fed;
    };
    auto SupplyAt=[](const FBreaker& Lip) {
        return Lip.Changes.IsEmpty()?FBreaker::FSupply{0.f,0.f,uint16((1u<<FBreaker::Bands)-1u)}:Lip.Changes.Last();
    };
    auto LimitFeed=[](FBreaker& Lip,float Joined,float LostHead,uint16 Fed) {
        // A feed is at most one cell long. At exceptionally short time
        // steps stop the tail rather than overwrite any released parcel.
        if(!Fed||Lip.Changes.Num()>=64) Lip.FeedTime=Joined;
        else Lip.Changes.Add({Joined,LostHead,Fed});
    };
    // The local height field still owns all the water. Cut the feed
    // of an airborne sheet if a course closes or its pressure falls.
    if(Dt>0.f) for(auto& Lip:Breakers) {
        if(Lip.HalfHeight<=0.f||Lip.Age-Dt>=Lip.FeedTime) continue;
        const auto Prior=SupplyAt(Lip);
        uint16 Fed=0;
        double Supply=0.;
        for(const auto& Slot:Slots) if(V::DistSquared2D(Slot.At,Lip.Foot)<.01) {
            // All open heights on this ray share one intake and pressure.
            Supply=Slot.TotalHead;
            Fed|=FeedMask(Lip,Slot);
        }
        Fed&=Prior.Open;
        const float Joined=FMath::Max(0.f,Lip.Age-Dt);
        const double LaunchHead=Lip.Foot.Z+Lip.Throw.SizeSquared()/(2.*Gravity);
        const float LostHead=LaunchHead>Supply+UE_SMALL_NUMBER?float(LaunchHead-Supply):0.f;
        if(Fed!=Prior.Open||LostHead!=Prior.LostHead) LimitFeed(Lip,Joined,LostHead,Fed);
    }
    if(Slots.IsEmpty()) return;
    // Sample open slits in proportion to measured discharge. The
    // whole exposed interval leaves together. DrawBreakers recovers
    // the individual head and speed at every height along the slit.
    const int First=FMath::FloorToInt(Seconds*68.);
    const int Last=FMath::FloorToInt((Seconds+Dt)*68.);
    for(int j=First;j<Last;++j) {
        const double Target=Flow*FMath::Fmod((j+.5)*.61803398875,1.);
        for(const auto& Slot:Slots) if(Slot.End>=Target) {
            const double Span=.5*(Slot.Top-Slot.Bottom);
            const V Foot=Slot.At+Up*(Slot.Bottom+Span);
            const double Speed=FMath::Sqrt(2.*Gravity*(Slot.TotalHead-Foot.Z));
            const double Lift=.17*Speed;
            const V Run=Slot.Out*FMath::Sqrt(Speed*Speed-Lift*Lift);
            const int Before=Breakers.Num();
            BreakSurface(Foot,V::ZeroVector,Run+Up*Lift,Width/6.f,float(Span));
            if(Breakers.Num()>Before) {
                // A launch between ticks has already travelled part
                // of the step by the time the surface is published.
                auto& Pulse=Breakers.Last();
                Pulse.Age=FMath::Max(0.f,float(Seconds+Dt-(j+1)/68.));
                // A moving course can expose a taller slot whose centre
                // is far from the last launch on this same ray. Hand off
                // only the shared heights at the new release instant.
                // Keep every earlier parcel and any still-open sibling.
                for(int k=0;k<Before;++k) {
                    auto& Old=Breakers[k];
                    const float Elapsed=Old.Age-Pulse.Age;
                    if(Old.HalfHeight<=0.f||Elapsed<0.f||Elapsed>=Old.FeedTime||
                        V::DistSquared2D(Slot.At,Old.Foot)>=.01) continue;
                    const auto Prior=SupplyAt(Old);
                    const uint16 RemainingBands=Prior.Open&~FeedMask(Old,Slot);
                    if(RemainingBands!=Prior.Open) LimitFeed(Old,Elapsed,Prior.LostHead,RemainingBands);
                }
            }
            if(S.SurgeRun&&!S.ProfileRun&&Seconds<3.41&&FParse::Param(FCommandLine::Get(),TEXT("WaterSight"))) {
                // Capture the launch against the last published waterline.
                // The fluid and its surface can be one solver step apart.
                const int Cell=CellAt(Foot);
                if(!Aperture.IsValidIndex(Cell)) break;
                const double SpeedOut=(Slot.Out|V(Qx[Cell],Qy[Cell],0.))/FMath::Max(1.f,H[Cell]);
                const V Apex=Foot+Run*(Lift/Gravity)+Up*(.5*Lift*Lift/Gravity);
                const int Peak=CellAt(Apex);
                if(!H.IsValidIndex(Peak)) break;
                UE_LOG(LogTemp,Display,TEXT("Water port %d cell %d %d opening %.3f supply %.2f jet %.2f receiving %.2f air %.3f exit %.2f apex %.2f accepted %d count %d"),
                    S.Frame-48,Cell%N-Source%N,Cell/N-Source/N,double(Aperture[Cell]),
                    double(Head(CellAt(Slot.At-Slot.Out*Width))),Run.Size(),SpeedOut,
                    Froth.IsEmpty()?0.:double(Froth[Cell]),Foot.Z-SurfaceZ(Foot-Origin,Cell),
                    Apex.Z-SurfaceZ(Apex-Origin,Peak),Breakers.Num()>Before?1:0,Breakers.Num());
            }
            break;
        }
    }
}

void FFlood::Step(float Dt)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Flood_Step);
    // Expire cuts not seen on this step. Only a completed interval
    // separates two observations, even if the frame duration changes.
    for(auto It=CutFilms.CreateIterator();It;++It) {
        if(It.Key().IsValid()&&It.Value().Interval==0.f) It.Value().Interval=Dt;
        else It.RemoveCurrent();
    }
    // Hydrostatic reconstruction over steps in the road. Opposite sides
    // of an edge receive equal water and advected momentum. The bed bears
    // the difference between the two hydrostatic pressure forces.
    float Left=Dt;
    while(Left>0) {
        float Fastest=1;
        for(int i=0;i<Cells;i++) {
            if(H[i]<.01f) continue;
            const float Vmax=FMath::Max(FMath::Abs(Qx[i]),FMath::Abs(Qy[i]))/H[i];
            Fastest=FMath::Max(Fastest,Vmax+FMath::Sqrt(Gravity*H[i]));
        }
        const float Advance=FMath::Min(Left,FMath::Min(.02f,.38f*Width/Fastest));
        Left-=Advance;
        const float K=Advance/Width;
        Seconds+=Advance;
        float Feed=FMath::Min(Remaining,Advance*(Seconds<.55f?2600.f:534.f));
        Remaining-=Feed;
        // A broken riser lands water on an annulus. Feeding only the
        // centre cells makes a standing hill. Spread the same volume
        // over the landing footprint with outward momentum.
        if(Feed>0.f) {
            const double Head=FMath::Sqrt(HeadRatio());
            const double Reach=1.89*Head*FMath::SmoothStep(0.,.97,double(Seconds));
            const uint64 Screen=JetScreen.Get(uint64(0));
            float Weights[49],Sum=0;
            for(int j=0;j<49;j++) {
                const int X=j%7-3,Y=j/7-3;
                const int Cell=Source+X+Y*N;
                const double Reach2=X*X+Y*Y;
                const double Annulus=FMath::Exp(-.86*FMath::Square(FMath::Sqrt(Reach2)-Reach));
                Weights[j]=!(Screen&(uint64(1)<<j))&&Bed[Cell]<=Bed[Source]+23.?float(Annulus):0.f;
                Sum+=Weights[j];
            }
            for(int j=0;j<49;j++) if(Weights[j]>0.f) {
                const int X=j%7-3,Y=j/7-3;
                const int Cell=Source+X+Y*N;
                const float Portion=Feed*Weights[j]/Sum;
                const double Speed=Portion*Head*134./FMath::Sqrt(1.+X*X+Y*Y);
                AddDepth(*this,Cell,Portion);
                Qx[Cell]+=Speed*X;Qy[Cell]+=Speed*Y;
            }
        }
        Transfer.Init(0,Cells);Dx.Init(0,Cells);Dy.Init(0,Cells);
        if(!Dye.IsEmpty()) NextDye.Init(0.f,Cells);
        auto Exchange=[&](int A,int B,float UL,float UR,float VL,float VR,
                          float West,float East,TArray<float>& Dn,TArray<float>& Dtng) {
            if(H[A]<.0001f&&H[B]<.0001f) return;
            const float Fraction=Aperture.IsEmpty()?1.f:FMath::Min(Aperture[A],Aperture[B]);
            // A completely closed course is a wall on both sides.
            // Zeroing the flux alone let the normal velocity persist
            // against the steel. Honour the same pressure boundary as
            // the standing shell until a gap actually opens.
            const float Lip=Fraction<=0.f?FMath::Max(Bed[A]+H[A],Bed[B]+H[B]):FMath::Max(Bed[A],Bed[B]);
            float L=FMath::Max(0.f,H[A]+Bed[A]-Lip),R=FMath::Max(0.f,H[B]+Bed[B]-Lip);
            // The part below the kerb can run up it. Spend normal
            // velocity head on the climb and the water already above
            // the lip. The rest of the sheet reflects off the face.
            float Over=0.f;
            auto Face=[&](int From,int To,float Into,float In,float Out,float Sign) {
                const float StepUp=Lip-Bed[From];
                float Blocked=FMath::Min(H[From],StepUp);
                if(Blocked>0.f&&Fraction>0.f&&Lip<1499.f) {
                    const float Head=.5f*Into*Into/Gravity-(StepUp-Blocked)-FMath::Max(L,R);
                    if(Head>0.f) {
                        // At fixed head q=h*sqrt(2g*(head-h)) peaks
                        // at h=2*head/3. Never draw a deeper layer
                        // than the submerged part of the upstream face.
                        const float Layer=FMath::Min(Blocked,(2.f/3.f)*Head);
                        const float ExitSpeed=FMath::Sqrt(2.f*Gravity*(Head-Layer));
                        const float Rate=Fraction*Layer*ExitSpeed;
                        Over=Sign*K*Rate;
                        Blocked=FMath::Max(0.f,Blocked-Rate/Into);
                        Dn[From]-=Over*In*Into;
                        Dn[To]+=Over*Out*ExitSpeed;
                    }
                }
                Dn[From]-=Sign*K*In*Blocked*Into*(2.f*Into+FMath::Sqrt(Gravity*H[From]));
            };
            if(Bed[A]<Lip&&UL>0.f) Face(A,B,UL,West,East,1.f);
            if(Bed[B]<Lip&&UR<0.f) Face(B,A,-UR,East,West,-1.f);
            if(L==0&&R==0&&Over==0.f) return;
            const float WestWave=FMath::Sqrt(Gravity*L),EastWave=FMath::Sqrt(Gravity*R);
            const float Speed=FMath::Max(FMath::Abs(UL)+WestWave,FMath::Abs(UR)+EastWave);
            float Flux=.5f*K*(L*UL+R*UR-Speed*(R-L));
            float Axial=.5f*K*(L*UL*UL+R*UR*UR-Speed*(R*UR-L*UL));
            float Pressure=.25f*K*Gravity*(L*L-R*R);
            // A steep free release can outrun the receiving water.
            // Retain the single mass flux and direct the pressure
            // impulse towards that flow. The sonic state satisfies
            // u + 2c = u0 + 2c0 and u = c at the open face.
            const float Drop=FMath::Abs(L-R);
            if(Drop>.5f*Width) {
                const bool Right=L>R;
                const float Deep=Right?L:R,Low=Right?R:L;
                const float Incident=Right?UL:-UR,Exit=Right?UR:-UL;
                const float Wave=Right?WestWave:EastWave;
                const float Critical=(2.f*Wave+Incident)/3.f;
                const float Column=Incident>=Wave?Deep:Critical*Critical/Gravity;
                if(Critical>0.f&&Column>Low) {
                    const float Aim=FMath::Max(Incident,Critical);
                    // The jump condition bounds the weight. A reflected
                    // or backed-up front keeps the symmetric pressure.
                    const float PushHead=.5f*Gravity*FMath::Square(Column-Low)*(Column+Low);
                    const float Back=Column*Low*FMath::Square(FMath::Max(0.f,Aim-Exit));
                    const float Clear=FMath::SmoothStep(0.f,.5f,(PushHead-Back)/FMath::Max(1.e-9f,PushHead+Back));
                    const float Grade=2.f*West*East*Drop/(Width*(West+East));
                    const float Outward=Right?Flux:-Flux;
                    const float Demand=Outward*Aim-(Axial+FMath::Abs(Pressure));
                    // A dry release from rest needs 2/3 of the net
                    // pressure at the receiver. Keep at least 1/3 at
                    // the donor, with exactly opposite corrections.
                    Axial+=Clear*FMath::SmoothStep(.5f,1.5f,Grade)*
                        FMath::Clamp(Demand,.0f,FMath::Abs(Pressure)/3.f);
                }
            }
            if(Fraction<1.f) {
                Flux*=Fraction;Axial*=Fraction;Pressure*=Fraction;
            }
            // Tangential speed is transported with the water. A gravity
            // wave can cross a stationary seam without swapping momentum
            // between parallel jets. A kerb overflow has its own donor.
            const float Cross=Flux*(Flux>0.f?VL:VR)+Over*(Over>0.f?VL:VR);
            Flux+=Over;
            Transfer[A]-=Flux*West;Transfer[B]+=Flux*East;
            if(!Dye.IsEmpty()) {
                // Transport the donor's pigment with the exact water
                // flux through the open part of this edge. The two
                // cells can have different physical widths.
                const float Carried=Flux*Dye[Flux>0.f?A:B];
                NextDye[A]-=Carried*West;
                NextDye[B]+=Carried*East;
            }
            Dn[A]+=(Pressure-Axial)*West;Dn[B]+=(Pressure+Axial)*East;
            Dtng[A]-=Cross*West;Dtng[B]+=Cross*East;
        };
        // A cell has one velocity for all four faces of this substep.
        // Keep only the two active rows. Preserve the order of edge
        // updates and include the first dry neighbour on either bank.
        struct FRow {float X[N],Y[N];int First,Last;};
        FRow Rows[2];
        auto Prepare=[&](int y) {
            auto& Row=Rows[y&1];
            Row.First=N; Row.Last=-1;
            for(int x=0;x<N;++x) {
                const int k=y*N+x;
                if(H[k]>=.0001f) {Row.First=FMath::Min(Row.First,x);Row.Last=x;}
                const float Depth=FMath::Max(.01f,H[k]);
                Row.X[x]=Qx[k]/Depth;
                Row.Y[x]=Qy[k]/Depth;
            }
        };
        Prepare(0);
        for(int y=0;y<N;++y) {
            const auto& A=Rows[y&1];
            const auto& B=Rows[(y+1)&1];
            const bool Across=y+1<N;
            if(Across) Prepare(y+1);
            const int First=FMath::Max(0,Across?FMath::Min(A.First-1,B.First):A.First-1);
            const int Last=Across?FMath::Max(A.Last,B.Last):A.Last;
            for(int x=First;x<=Last;++x) {
                const int k=y*N+x;
                if(x+1<N) Exchange(k,k+1,A.X[x],A.X[x+1],A.Y[x],A.Y[x+1],
                    Channel.Inverse[x],Channel.Inverse[x+1],Dx,Dy);
                if(Across) Exchange(k,k+N,A.Y[x],B.Y[x],A.X[x],B.X[x],
                    Channel.Inverse[y],Channel.Inverse[y+1],Dy,Dx);
            }
        }
        for(int k=0;k<Cells;k++) {
            const float Depth=FMath::Max(0.f,H[k]+Transfer[k]);
            if(!Dye.IsEmpty())
                Dye[k]=Depth>0.f?FMath::Clamp((Dye[k]*H[k]+NextDye[k])/Depth,0.f,1.f):0.f;
            H[k]=Depth;
            if(H[k]<.02f) {Qx[k]=Qy[k]=0;continue;}
            float Drag=1+Advance*(.21f+5.f/FMath::Max(1.f,H[k]));
            Qx[k]=(Qx[k]+Dx[k])/Drag;
            Qy[k]=(Qy[k]+Dy[k])/Drag;
            // Sub-cell jets are limited by the head of the 11.2 m vessel.
            float Limit=H[k]*1483.f;
            const float Flux2=Qx[k]*Qx[k]+Qy[k]*Qy[k];
            if(Flux2>Limit*Limit) {
                float Factor=Limit/FMath::Sqrt(Flux2);
                Qx[k]*=Factor;Qy[k]*=Factor;
            }
            if(k%N==0||k%N==N-1) Qx[k]=0;
            if(k<N||k>=Cells-N) Qy[k]=0;
        }
    }
}


// Sub-grid body wakes transfer the relative momentum to the sheet.
// Set up a bow wave by moving water from the stern into the front cell.
// Both cells use the same physical volume, even outside the fine grid.
namespace {
// Ground excludes moving bodies. Keep the same large members
// in the flow while a falling span is still structurally bonded.
bool WaterDebris(const FPart& Piece)
{
    return Piece.Kind==FPart::Loose||Piece.Kind==FPart::FallingSpan;
}

constexpr double WakeSpanCm=115.;

// Split an elongated hull into thirds. The end samples move with the
// rotation of the body and can cross the crest before the centre.
struct FWaterHull
{
    V Centre,Arm=V::ZeroVector;
    double Half,Radius,BoundsVolume=0.,Cap=0.;
    int Ends=0;
    double DisplacedRadius() const {
        // A rotating sheet sweeps a tall world box even when the steel
        // is only a few centimetres thick. Limit the water excluded by
        // all sections together to the volume of the local solid.
        if(BoundsVolume<=0.) return Radius;
        const double Area=BoundsVolume/(2.*Half*(2*Ends+1));
        return FMath::Min(Radius,FMath::Sqrt(Area/PI));
    }
    V Section(int k) const {return Centre+Arm*k;}
    explicit FWaterHull(UPrimitiveComponent* C) {
        Centre=C->Bounds.Origin;
        const V Extent=C->Bounds.BoxExtent;
        Half=FMath::Max(2.,Extent.Z);
        Radius=FMath::Clamp(Extent.Size2D()*.59,19.,177.);
        // A severed barrel can still span a wake even when neither
        // half is long enough to qualify as a general beam. Resolve
        // the cut and both end velocities down to that same length.
        const double Span2=Extent.SizeSquared();
        if(Span2<.25*WakeSpanCm*WakeSpanCm) return;
        const auto* Shape=Cast<Mesh>(C);
        const UStaticMesh* Model=Shape?Shape->GetStaticMesh():nullptr;
        const bool Cylinder=Model&&(Model->GetFName()==TEXT("Cylinder")||Model->GetFName()==TEXT("StreetCylinder"));
        if(!Cylinder&&Span2<108.*108.) return;
        const V Local=C->CalcBounds(FTransform::Identity).BoxExtent*C->GetComponentScale().GetAbs();
        int Major=Local.X>Local.Y?0:1;
        if(Local.Z>Local[Major]) Major=2;
        const bool Barrel=Cylinder&&Major==2&&2.*Local.Z>WakeSpanCm;
        if(!Barrel&&Span2<108.*108.) return;
        BoundsVolume=8.*Local.X*Local.Y*Local.Z;
        if((!Barrel&&Local[Major]<108.)||Local[Major]<1.36*FMath::Max(Local[(Major+1)%3],Local[(Major+2)%3])) return;
        // Resolve the ends of a long timber separately. A short
        // section follows the immersion and angular speed at its
        // own centre, including the first end to strike the water.
        const double Beam=FMath::Max(Local[(Major+1)%3],Local[(Major+2)%3]);
        Ends=Local[Major]>4.2*Beam?2:1;
        const double Run=Local[Major]/(2*Ends+1);
        Arm=C->GetComponentTransform().GetUnitAxis(static_cast<EAxis::Type>(Major+1))*(2.*Run);
        Half=FMath::Max(4.,Half-Ends*FMath::Abs(Arm.Z));
        // A rolling cylinder keeps the same draft. Its enclosing box
        // changes height by up to 41% as the corners turn through water.
        if(Barrel) {
            const FTransform& Frame=C->GetComponentTransform();
            Cap=FMath::Sqrt(FMath::Square(Local.X*Frame.GetUnitAxis(EAxis::X).Z)+
                FMath::Square(Local.Y*Frame.GetUnitAxis(EAxis::Y).Z));
            Half=Cap+.5*FMath::Abs(Arm.Z);
            BoundsVolume*=UE_DOUBLE_PI*.25;
        }
        Radius=FMath::Clamp(FMath::Sqrt(Run*Beam),13.,138.);
    }
};
}
namespace {
// The same four centres span the visible waterline and a moving
// contact. Use physical distances on the stretched outer cells.
struct FWaterLine {V Current; double Floor,Level;};
struct FWaterQuad {
    int Base;
    double DX,DY,U,W;
    FWaterQuad(int i,V Point) {
        constexpr int N=FFlood::N;
        const int x=i%N,y=i/N;
        const int a=FMath::Clamp(x-int(Point.X<Channel.Position[x]),0,N-2);
        const int b=FMath::Clamp(y-int(Point.Y<Channel.Position[y]),0,N-2);
        Base=a+b*N;
        DX=Channel.Position[a+1]-Channel.Position[a];DY=Channel.Position[b+1]-Channel.Position[b];
        U=FMath::Clamp((Point.X-Channel.Position[a])/DX,0.,1.);
        W=FMath::Clamp((Point.Y-Channel.Position[b])/DY,0.,1.);
    }
    // A tilted hull can cross a crest inside a single cell. Use the
    // same water columns as its pressure film. Reconstruct discharge
    // and depth before dividing, without crossing a dry bank or wall.
    FWaterLine Line(const FFlood& Flood,int Nearest) const {
        constexpr int N=FFlood::N;
        for(int k:{Base,Base+1,Base+N,Base+N+1}) {
            if(Flood.H[k]<1.f||Flood.Bed[k]>=1499.f||(!Flood.Aperture.IsEmpty()&&Flood.Aperture[k]<=0.f))
                return {V(Flood.Qx[Nearest],Flood.Qy[Nearest],0.)/Flood.H[Nearest],Flood.Bed[Nearest],Flood.Bed[Nearest]+Flood.H[Nearest]};
        }
        auto Mix=[&](const TArray<float>& Field) {
            return FMath::Lerp(FMath::Lerp(Field[Base],Field[Base+1],U),
                FMath::Lerp(Field[Base+N],Field[Base+N+1],U),W);
        };
        const double Depth=Mix(Flood.H),Floor=Mix(Flood.Bed);
        return {V(Mix(Flood.Qx),Mix(Flood.Qy),0.)/Depth,Floor,Floor+Depth};
    }
};

// Angular velocity of the resolved current, in radians per second.
// A flat sheet and a purely converging front have no spin. Mirror
// velocity at a dry shore so a cell edge cannot generate a vortex.
double WaterSpin(const FFlood& Flood,int i)
{
    constexpr int N=FFlood::N;
    const int x=i%N,y=i/N;
    if(!x||!y||x+1==N||y+1==N||Flood.H[i]<2.f) return 0.;
    auto Sample=[&](const TArray<float>& Flux,int k) {
        if(Flood.H[k]<2.f) k=i;
        return Flux[k]/Flood.H[k];
    };
    const double Across=(Sample(Flood.Qy,i+1)-Sample(Flood.Qy,i-1))/(Channel.Position[x+1]-Channel.Position[x-1]);
    const double Along=(Sample(Flood.Qx,i+N)-Sample(Flood.Qx,i-N))/(Channel.Position[y+1]-Channel.Position[y-1]);
    return .5*(Across-Along);
}

// Fraction of a cylindrical strip below a horizontal plane. The projected
// disc has half-height Cap. Average its segment area over the axial rise
// of the strip so a tilted log can enter the water at just one end.
double CylinderBelow(double Level,double Half,double Cap)
{
    if(Level<=-Half) return 0.;
    if(Level>=Half) return 1.;
    const double Rise=Half-Cap;
    const bool FlatAxis=Rise<=1.e-5*Cap;
    auto Segment=[&](double X) {
        if(X<=-1.) return 0.;
        if(X>=1.) return FlatAxis?1.:X;
        const double Edge=FMath::Sqrt(1.-X*X);
        const double Area=.5+(FMath::Asin(X)+X*Edge)/UE_DOUBLE_PI;
        // Exact antiderivative of Area for an inclined strip.
        return FlatAxis?Area:X*Area+(2./(3.*UE_DOUBLE_PI))*Edge*Edge*Edge;
    };
    if(FlatAxis) return Segment(Level/Cap);
    return (Cap/(2.*Rise))*(Segment((Level+Rise)/Cap)-Segment((Level-Rise)/Cap));
}
// Interpolate the part of the section in water. Use those same
// weights to scatter the opposite impulse into the contributing
// columns. A dry neighbour cannot acquire momentum through a wall.
struct FWetSection {
    double Wet=0.,InverseMass=0.;
    V Flow=V::ZeroVector;
    int Count=0,Cell[4];
    double Return[4];
    FWetSection(const FFlood& Flood,V At,double Half,int i,double Cap=0.) {
        constexpr int N=FFlood::N;
        constexpr double Width=FFlood::Width;
        if(i<0||Flood.Bed[i]>=1499.f) return;
        const auto [Base,DX,DY,U,W]=FWaterQuad(i,At-Flood.Origin);
        auto Closed=[&](int k) {
            return Flood.Bed[k]>=1499.f||(!Flood.Aperture.IsEmpty()&&Flood.Aperture[k]<=0.f);
        };
        auto Include=[&](int k,double Share) {
            if(Share<=0.||Flood.H[k]<1.f||Closed(k)) return;
            if(k%N!=i%N&&k/N!=i/N&&Closed(i-i%N+k%N)&&Closed(k-k%N+i%N)) return;
            const double Low=FMath::Max(At.Z-Half,double(Flood.Bed[k]));
            const double High=FMath::Min(At.Z+Half,double(Flood.Bed[k]+Flood.H[k]));
            if(High<=Low) return;
            const double Weight=Cap>1.e-5?Share*FMath::Clamp(
                CylinderBelow(High-At.Z,Half,Cap)-CylinderBelow(Low-At.Z,Half,Cap),0.,1.):
                Share*(High-Low)/(2.*Half);
            if(Weight<=0.) return;
            const double Area=.001*Width*Width*Channel.Scale[k%N]*Channel.Scale[k/N];
            Flow+=V(Flood.Qx[k],Flood.Qy[k],0.)*(Weight/Flood.H[k]);
            Wet+=Weight;
            Cell[Count]=k;
            Return[Count++]=Weight/Area;
            InverseMass+=Weight*Weight/(Area*Flood.H[k]);
        };
        Include(Base,(1.-U)*(1.-W));Include(Base+1,U*(1.-W));
        Include(Base+N,(1.-U)*W);Include(Base+N+1,U*W);
        if(Wet>1.e-8) {
            Flow/=Wet;
            InverseMass/=Wet*Wet;
        } else Wet=0.;
    }
    // First moment of the same four water columns used by React.
    // A flat sheet has no sideways lever. A sloping front supports
    // the upstream shoulder before the water reaches the far flank.
    V CentreOffset(const FFlood& Flood,V At,double Half) const {
        V Offset(0.);
        for(int j=0;j<Count;++j) {
            const int i=Cell[j];
            const double Low=FMath::Max(At.Z-Half,double(Flood.Bed[i]));
            const double High=FMath::Min(At.Z+Half,double(Flood.Bed[i]+Flood.H[i]));
            const double Area=.001*FFlood::Width*FFlood::Width*Channel.Scale[i%FFlood::N]*Channel.Scale[i/FFlood::N];
            V Mid=Flood.AtCell(i);
            Mid.Z=(Low+High)*.5;
            Offset+=(Mid-At)*(Area*Return[j]);
        }
        return Offset/Wet;
    }
    V Arm(const FFlood& Flood,V At,double Half) const {
        // A narrow body can be smaller than a single water cell.
        return CentreOffset(Flood,At,Half).GetClampedToMaxSize(Half);
    }
    // Keep the edge stencil, dry walls and wet weights identical for
    // surface crossing and for the vertical motion of a water parcel.
    template<class FDifference>
    double ColumnRate(const FFlood& Flood,FDifference Difference) const {
        if(Wet<=0.) return 0.;
        constexpr int N=FFlood::N;
        double Rate=0.;
        for(int j=0;j<Count;++j) {
            const int i=Cell[j];
            auto Open=[&](int k) {
                return Flood.H[k]>=1.f&&Flood.Bed[k]<1499.f&&
                    (Flood.Aperture.IsEmpty()||Flood.Aperture[k]>0.f);
            };
            auto Along=[&](int Axis,int Stride,const TArray<float>& Flux) {
                const int A=Axis>0&&Open(i-Stride)?i-Stride:i;
                const int B=Axis+1<N&&Open(i+Stride)?i+Stride:i;
                if(A==B) return 0.;
                const double Reach=Channel.Position[Axis+(B!=i)]-Channel.Position[Axis-(A!=i)];
                return Difference(i,A,B,Stride,Flux)/Reach;
            };
            const double Area=.001*FFlood::Width*FFlood::Width*Channel.Scale[i%N]*Channel.Scale[i/N];
            Rate+=Return[j]*Area*(Along(i%N,1,Flood.Qx)+Along(i/N,N,Flood.Qy));
        }
        return Rate/Wet;
    }
    // The apparent rise seen by a moving observer also includes the
    // horizontal motion of that observer across the surface gradient.
    double SurfaceRate(const FFlood& Flood,V Observer) const {
        return ColumnRate(Flood,[&](int,int A,int B,int Stride,const TArray<float>& Flux) {
            const double Speed=Stride==1?Observer.X:Observer.Y;
            const double Rise=Flood.H[B]+Flood.Bed[B]-Flood.H[A]-Flood.Bed[A];
            return Speed*Rise-(Flux[B]-Flux[A]);
        });
    }
    // With depth-uniform horizontal velocity, incompressibility gives
    // w(z) = u dot grad(bed) - (z-bed) div(u). Evaluate at the centre
    // of the immersed interval, using the fluid velocity, not the log's.
    double VerticalCurrent(const FFlood& Flood,double Z,double Half) const {
        return ColumnRate(Flood,[&](int i,int A,int B,int,const TArray<float>& Flux) {
            const double Low=FMath::Max(Z-Half,double(Flood.Bed[i]));
            const double High=FMath::Min(Z+Half,double(Flood.Bed[i]+Flood.H[i]));
            const double Depth=.5*(Low+High)-Flood.Bed[i];
            const double AlongBed=double(Flux[i])/Flood.H[i]*(Flood.Bed[B]-Flood.Bed[A]);
            const double Spread=double(Flux[B])/Flood.H[B]-double(Flux[A])/Flood.H[A];
            return AlongBed-Depth*Spread;
        });
    }
    void React(FFlood& Flood,V Impulse) const {
        for(int i=0;i<Count;i++) {
            const V Q=Impulse*(Return[i]/Wet);
            Flood.Qx[Cell[i]]-=Q.X;
            Flood.Qy[Cell[i]]-=Q.Y;
        }
    }
};

// The same mast and collars support the street fixtures and obstruct
// the current. A torn mast no longer provides a fixed bearing.
template<class Visitor>
void WetMasts(const FFlood& Flood,const FStreet& S,Visitor&& Visit)
{
    for(const auto& Signal:S.Crossings) {
        if(Signal.Slots.IsEmpty()) continue;
        const int i=Flood.CellAt(Signal.Base);
        if(i<0||Flood.H[i]<2.f) continue;
        const double Level=Flood.Bed[i]+Flood.H[i];
        const double Height=Signal.Lamp?579.:796.;
        const double Foot=FMath::Max(double(Flood.Bed[i]),Signal.Base.Z+(Signal.Lamp?9.:0.));
        const double Depth=FMath::Min(Level,Signal.Base.Z+Height)-Foot;
        if(Depth<1.) continue;
        const double Radius=Signal.Lamp?7.:9.;
        double Area=2.*Radius*Depth,Skin=Radius;
        if(!Signal.Lamp) for(int j=0;j<4;j++) {
            const double Low=Signal.Base.Z+10.+j*16.,High=Low+16.;
            const double Diameter=39.-4.*j;
            Area+=FMath::Max(0.,FMath::Min(Level,High)-FMath::Max(Foot,Low))*(Diameter-2.*Radius);
            if(Level>=Low&&Level<High) Skin=.5*Diameter;
        }
        Visit(i,Signal.Base+Up*(Level-Signal.Base.Z),Skin,Area,Depth,Level<=Signal.Base.Z+Height);
    }
}

// Return some of the work lost to drag to two streams past the ends.
// Their impulses cancel. Their energy includes the existing current in
// each cell, so an already diverging flow cannot gain the same kick twice.
void PartCurrent(FFlood& Flood,V At,V Arm,double Beam,V Impulse,double Work)
{
    if(Work<=0.||Impulse.SizeSquared()<1.) return;
    constexpr int N=FFlood::N;
    constexpr double Width=FFlood::Width;
    const V Down=Dir(Impulse),Side=Up^Down;
    const double Run=Side|Arm;
    const double Broad=FMath::Clamp(FMath::Abs(Run)/Beam,0.,1.);
    const V Reach=Arm*((1.-Broad)*FMath::Sign(Arm|Down));
    const V Face=At-Reach-Down*(Beam*.6);
    const V Span=Arm*(Broad*FMath::Sign(Run))+Side*(Beam+.62*Width);
    const int L=Flood.CellAt(Face-Span),R=Flood.CellAt(Face+Span);
    auto Wet=[&](int i) {
        return i>=0&&Flood.H[i]>=1.f&&Flood.Bed[i]<1499.f&&
            (Flood.Aperture.IsEmpty()||Flood.Aperture[i]>0.f);
    };
    if(L==R||!Wet(L)||!Wet(R)) return;

    // Behind the obstacle the two streams roll into the slower core.
    // Close each circulation around four wet cells. Equal impulses on
    // opposing edges give zero net thrust. Scaling by the perimeter
    // cancels the pair's torque even on stretched street cells.
    struct FStream {int Cell;V Direction;};
    TArray<FStream,TInlineAllocator<10>> Streams;
    auto Add=[&](int Cell,V Direction) {
        for(auto& Stream:Streams) if(Stream.Cell==Cell) {Stream.Direction+=Direction;return;}
        Streams.Add({Cell,Direction});
    };
    Add(L,-Side);Add(R,Side);
    const V Lee=At+Reach+Down*(Beam+.72*Width);
    auto Corner=[&](V Point)->int {
        const int i=Flood.CellAt(Point);
        if(!Wet(i)) return INDEX_NONE;
        const int k=FWaterQuad(i,Point-Flood.Origin).Base;
        return Wet(k)&&Wet(k+1)&&Wet(k+N)&&Wet(k+N+1)?k:INDEX_NONE;
    };
    const int AftL=Corner(Lee-Span),AftR=Corner(Lee+Span);
    if(AftL>=0&&AftR>=0&&AftL!=AftR) for(int k:{AftL,AftR}) {
        const int x=k%N,y=k/N;
        const double DX=Channel.Position[x+1]-Channel.Position[x];
        const double DY=Channel.Position[y+1]-Channel.Position[y];
        const double Spin=(k==AftL?-Width:Width)/(DX+DY);
        Add(k,V(-Spin,Spin,0.));Add(k+1,V(-Spin,-Spin,0.));
        Add(k+N,V(Spin,Spin,0.));Add(k+N+1,V(Spin,-Spin,0.));
    }
    // A tile may receive several impulses at once. Sum them first so
    // the work limit includes every cross term in its kinetic energy.
    auto Mass=[&](int i) {return .001*Width*Width*Channel.Scale[i%N]*Channel.Scale[i/N]*Flood.H[i];};
    double A=0.,B=0.;
    for(const auto& [k,Direction]:Streams) {
        A+=.5*Direction.SizeSquared()/Mass(k);
        B+=(Direction.X*Flood.Qx[k]+Direction.Y*Flood.Qy[k])/Flood.H[k];
    }
    if(A<=0.) return;
    const double Limit=(FMath::Sqrt(B*B+4.*A*.42*Work)-B)/(2.*A);
    const double Turn=FMath::Min(.49*Impulse.Size(),Limit);
    for(const auto& [k,Direction]:Streams) {
        const V Delta=Direction*(Turn/Mass(k));
        Flood.Qx[k]+=Delta.X*Flood.H[k];Flood.Qy[k]+=Delta.Y*Flood.H[k];
        if(!Flood.Froth.IsEmpty()) {
            const double Blend=1.-FMath::Exp(-2.*Delta.Size()/FMath::Sqrt(Flood.Gravity*Flood.H[k]));
            Flood.Froth[k]+=float((1.-Flood.Froth[k])*Blend);
        }
    }
}

void ObstructMasts(FFlood& Flood,const FStreet& S,float Dt)
{
    constexpr int N=FFlood::N;
    constexpr double Width=FFlood::Width;
    WetMasts(Flood,S,[&](int i,V At,double Radius,double Area,double Depth,bool Exposed) {
        const double Wet=Flood.H[i];
        const V Flow=V(Flood.Qx[i],Flood.Qy[i],0.)/Wet;
        const double Speed=Flow.Size();
        if(Flood.Aperture.IsEmpty()) Flood.Aperture.Init(1.f,FFlood::Cells);
        const double WidthScale=FMath::Min(Channel.Scale[i%N],Channel.Scale[i/N]);
        Flood.Aperture[i]=FMath::Min(Flood.Aperture[i],float(1.-Area/(Wet*Width*WidthScale)));
        if(Speed<1.) return;
        // A fixed cylinder transfers the drag reaction to its foundation.
        const double Kg=.001*Width*Width*Channel.Scale[i%N]*Channel.Scale[i/N]*Wet;
        const double Swept=.5*.001*1.12*Area*Speed*Dt;
        const double Exchange=Kg*Swept/(Kg+Swept);
        const V Impulse=Flow*Exchange;
        Flood.Qx[i]-=Impulse.X*Wet/Kg;Flood.Qy[i]-=Impulse.Y*Wet/Kg;
        const double Work=Speed*Speed*Exchange*(1.-.5*Exchange/Kg);
        PartCurrent(Flood,At,V::ZeroVector,Radius,Impulse,Work);
        const double Head=FMath::Min3(Speed*Speed/(2.*Flood.Gravity),.51*Depth,1.3*Radius);
        if(Exposed&&Head>1.) Flood.Bows.Add({Flat(At-Flood.Origin),-Flow/Speed,Radius,Head});
    });
}

// As on takeoff, Chaos already owns the force. Send only its moment
// into the shoulder and pelvic response. Inertia follows live tuning.
void WaterMoment(FCreature& Animal,V Arm,V Impulse)
{
    if(Animal.Mass<=0.f||Animal.Curl||Animal.Squeeze) return;
    Animal.WaterImpulse+=Flat(Impulse);
    const double Inertia=Animal.PhysicalMass()*FMath::Square(Animal.FreeRadius())*
        Animal.Body->BodyInstance.InertiaTensorScale.X;
    if(Inertia>0.) Animal.TurnBody((Arm^Impulse)/Inertia);
}

double WaterInverseMass(UPrimitiveComponent* C,V Point,V Axis)
{
    const auto* Rigid=C->GetBodyInstance();
    const auto Basis=Rigid->GetMassSpaceToWorldSpace();
    const V Arm=Basis.InverseTransformVectorNoScale((Point-Basis.GetLocation())^Axis);
    const V Moment=Rigid->GetBodyInertiaTensor().ComponentMax(V(.001));
    return 1./FMath::Max(.001,double(C->GetMass()))+(Arm|(Arm/Moment));
}

// The shin couples only part of its work into the water. Phase and
// propagation still use the full time interval.
constexpr double ShinCoupling=.32;

// The hip and ankle share an immersed strip. A planted pad transfers
// its share to the supporting object. A free pad can only deflect in
// the plane normal to the leg, like a heel swung by a landing impulse.
struct FWaterLeg {
    V Hip,Foot,Along,Velocity,BendStroke=V::ZeroVector,BendRate=V::ZeroVector;
    // The trace subtracts both endpoints. The velocity rises linearly
    // from either joint to the residual measured at the knee.
    V BendAt(double Share) const {return BendRate*(2.*FMath::Min(Share,1.-Share));}
    UPrimitiveComponent* Support=nullptr;
    double Volume=0.,SurfaceShare=0.;
    double AnkleShare(V Point) const {
        const V Span=Foot-Hip;
        return FMath::Clamp(((Point-Hip)|Span)/FMath::Max(1.,Span.SizeSquared()),0.,1.);
    }
    V VelocityAt(const FCreature& Animal,int Leg,V Point,double Share) const {
        if(Support) {
            const V Base=Support->IsSimulatingPhysics()?Support->GetPhysicsLinearVelocityAtPoint(Foot):V::ZeroVector;
            return FMath::Lerp(Animal.Body->GetPhysicsLinearVelocityAtPoint(Hip),Base,Share);
        }
        const auto& Pad=Animal.Pads[Leg];
        return Animal.Body->GetPhysicsLinearVelocityAtPoint(Point)+
            (Pad.WaterStroke+V::VectorPlaneProject(Pad.DriftRate,Along))*Share;
    }
    FWaterLeg(const FCreature& Animal,const FScan& Scan,int Leg,V Mid,double Half,double Radius)
    : Hip(Mid),Foot(Mid),Along(Up) {
        if(Leg>=4) {
            Velocity=Animal.Body->GetPhysicsLinearVelocityAtPoint(Mid);
            return;
        }
        Hip=Animal.Hide->GetComponentTransform().TransformPosition(V(Scan.Hips[Leg]));
        Foot=Animal.Feet[Leg+6];
        Along=(Foot-Hip).GetSafeNormal(1.e-6,-Up);
        const double Scale=Animal.FreeRadius();
        const double Bulk=Scan.RestVolume*Scale*Scale*Scale;
        Volume=FMath::Min(.155,2.*PI*Radius*Radius*Half/FMath::Max(1.,Bulk));
        Support=Animal.Pads[Leg].Support.Get();
        SurfaceShare=AnkleShare(Mid);
        Velocity=VelocityAt(Animal,Leg,Mid,SurfaceShare);
    }
    void Load(FFlood& Flood,FCreature& Animal,int Leg,V At,double Half,double Radius,float Dt,bool Report) const {
        const FWetSection Water(Flood,At,Half,Flood.CellAt(At));
        if(Water.Wet<=0.||Dt<=0.) return;
        // The visible cut locates the shin in plan. Drag acts at the
        // centre of the immersed strip, below the dry leg midpoint.
        // Match stroke, support shares and torque to the same point.
        const V WetPoint=At+Up*Water.CentreOffset(Flood,At,Half).Z;
        const double Lerp=AnkleShare(WetPoint);
        // A surface cut samples one height. Drag acts over the whole
        // wet strip. Integrate the linear bend from either end to its
        // peak at midspan, including when both halves are immersed.
        const double Centre=FMath::Min(1.,FMath::Abs(WetPoint.Z-At.Z)/Half);
        const double Fold=Centre>=Water.Wet?1.-Centre:
            1.-.5*(Water.Wet+Centre*Centre/Water.Wet);
        const V Slip=Water.Flow-Flat(VelocityAt(Animal,Leg,WetPoint,Lerp)+BendRate*Fold);
        const double Speed=Slip.Size();
        if(Speed<1.) return;
        const V Axis=Slip/Speed;
        const double LegKg=FMath::Max(.001,Volume*Animal.PhysicalMass());
        const V Flex=V::VectorPlaneProject(Axis,Along)*Lerp;
        const bool Moving=Support&&Support->IsSimulatingPhysics();
        const V BodyPoint=Support?Hip:WetPoint;
        const double BodyShare=Support?1.-Lerp:1.;
        double Inv=Water.InverseMass+BodyShare*BodyShare*WaterInverseMass(Animal.Body,BodyPoint,Axis);
        if(Moving) Inv+=Lerp*Lerp*WaterInverseMass(Support,Foot,Axis);
        if(!Support) Inv+=Flex.SizeSquared()/LegKg;
        const double Rate=ShinCoupling*Water.Wet*Speed/FMath::Max(9.,Radius);
        const double Push=FMath::Min(920.,Speed)*FMath::Min(1./Inv,LegKg*(1.-FMath::Exp(-Rate*Dt)));
        const V Force=Axis*(Push/Dt);
        Animal.Body->AddForceAtLocation(Force*BodyShare,BodyPoint);
        WaterMoment(Animal,BodyPoint-Animal.Pos(),Axis*(Push*BodyShare));
        if(Moving) Support->AddForceAtLocation(Force*Lerp,Foot);
        if(!Support) Animal.Pads[Leg].DriftRate+=Flex*(Push/LegKg);
        Water.React(Flood,Axis*Push);
        const double Lost=Push*(Speed-.5*Inv*Push);
        PartCurrent(Flood,WetPoint,V::ZeroVector,Radius,Axis*Push,Lost);
        if(Report) UE_LOG(LogTemp,Display,TEXT("Water leg %d force %.2f N transferred %.2f N moving %d free %.2f cm/s"),
            Leg,Push*.01/Dt,Push*(1.-BodyShare)*.01/Dt,int(Moving),Support?0.:Flex.Size()*Push/LegKg);
    }
};

// A forefoot can enter the current a full cell before the body.
// This is a broad-phase query only. The posed skin below determines
// which section actually crosses the surface and carries pressure.
bool PadInWater(const FFlood& Flood,const FCreature& Animal)
{
    if(!Animal.Body||!Animal.Hide||!Animal.UsesPads()||Animal.Curl||Animal.Pose.IsEmpty()||
        !Animal.Feet.IsValidIndex(9)) return false;
    const double Reach=.19*Animal.FreeRadius();
    for(int Leg=0;Leg<4;++Leg) {
        if(Animal.Severed&(1<<Leg)) continue;
        const V Sole=Animal.Feet[6+Leg];
        const int i=Flood.CellAt(Sole);
        if(i<0||Flood.Bed[i]>=1499.f) continue;
        auto Touches=[&](int k) {
            return Flood.H[k]>=3.f&&Flood.Bed[k]<1499.f&&Sole.Z+Reach>=Flood.Bed[k]&&
                Sole.Z-Reach<=Flood.Bed[k]+Flood.H[k];
        };
        if(Touches(i)) return true;
        // A toe can enter the shallows before its centre. Admit the
        // footprint here. WaterSections still tests the actual skin.
        const V Local=Sole-Flood.Origin;
        const int LeadX=Channel.Lane(Local.X+Reach),LeadY=Channel.Lane(Local.Y+Reach);
        const int FirstX=FMath::Max(0,Channel.Lane(Local.X-Reach));
        const int LastX=LeadX<0?FFlood::N-1:LeadX,LastY=LeadY<0?FFlood::N-1:LeadY;
        for(int y=FMath::Max(0,Channel.Lane(Local.Y-Reach));y<=LastY;++y)
            for(int x=FirstX;x<=LastX;++x) {
                const int k=x+y*FFlood::N;
                if(k!=i&&Touches(k)&&(Flood.Aperture.IsEmpty()||Flood.Aperture[k]>0.f)) return true;
            }
    }
    return false;
}

int HockSlot(const FStreet& S,const FCreature& Animal)
{
    return &Animal==&S.Player?0:&Animal==&S.Rival?1:2;
}

// Physics samples the conservative depth at the start of the step.
// The visible lip follows the final pose and the displaced triangles.
template<bool Render,class Visitor>
bool WaterSections(const FFlood& Flood,FStreet& S,const FCreature& Animal,Visitor&& Visit)
{
    const auto& H=Flood.H;
    const auto& Bed=Flood.Bed;
    const auto CellAt=[&](V At){return Flood.CellAt(At);};
    if(!Animal.Body||!Animal.Hide||!Animal.UsesPads()||Animal.Curl||Animal.Pose.IsEmpty()) return false;
    const int Cell=CellAt(Animal.Pos());
    if((Cell<0||H[Cell]<3.f||Animal.Pos().Z-Animal.Radius()*1.34>H[Cell]+Bed[Cell])&&
       !PadInWater(Flood,Animal)) return false;
    const auto& Surface=S.LoadScan(Animal.Anatomy)[0];
    const auto& SkinFrame=Animal.Hide->GetComponentTransform();
    const double R=Animal.FreeRadius();
    if(Surface.Bones.Num()!=Animal.Pose.Num()||Surface.Weights.Num()!=Animal.Pose.Num()) return false;
    struct FSection {
        V Sum=V::ZeroVector,Second=V::ZeroVector;
        double Weight=0.,Bottom=DBL_MAX,Top=-DBL_MAX;
        void Add(V Point,double W) {
            Sum+=Point*W;
            Second+=V(Point.X*Point.X,Point.X*Point.Y,Point.Y*Point.Y)*W;
            Weight+=W;
        }
    } Wet[5],Below[4];
    for(int j=0;j<Animal.Pose.Num();j+=(Render?7:3)) {
        const int Bone=Surface.Bones[j].R;
        // Use the same assignment as the fragment contacts. The body
        // sphere extends to the pavement even when the belly is dry.
        const int Leg=Bone>=1&&Bone<=12&&Surface.Weights[j].A<144?(Bone-1)/3:4;
        if(Leg<4&&(Animal.Severed&(1<<Leg))) continue;
        const V Point=SkinFrame.TransformPosition(Animal.Pose[j]);
        const int k=CellAt(Point);
        if(k<0||H[k]<1.f) continue;
        auto& Section=Wet[Leg];
        Section.Bottom=FMath::Min(Section.Bottom,Point.Z);
        Section.Top=FMath::Max(Section.Top,Point.Z);
        const double Level=Bed[k]+H[k];
        if(!Render&&Leg<4&&Point.Z<Level) Below[Leg].Add(Point,1.);
        if(FMath::Abs(Point.Z-Level)>.23*R+(Render?68.:0.)) continue;
        const double Delta=FMath::Abs(Point.Z-(Render?Flood.SurfaceZ(Point-Flood.Origin,k):Level));
        if(Delta>.23*R) continue;
        const double W=1.-FMath::SmoothStep(.04*R,.23*R,Delta);
        Section.Add(Point,W);
    }
    for(int j=0;j<5;j++) {
        auto& Section=Wet[j];
        if(Section.Weight<2.) {
            // A submerged leg still displaces water and carries drag
            // when the visible surface lies above every skin vertex.
            if(Render||j>=4||Below[j].Weight<2.) continue;
            Section.Sum=Below[j].Sum;
            Section.Second=Below[j].Second;
            Section.Weight=Below[j].Weight;
        }
        V Mid=Section.Sum/Section.Weight;
        const V Covariance=Section.Second/Section.Weight-V(Mid.X*Mid.X,Mid.X*Mid.Y,Mid.Y*Mid.Y);
        const double Radius=FMath::Clamp(FMath::Sqrt(FMath::Max(0.,Covariance.X+Covariance.Z)),.11*R,(j==4?.93:.34)*R);
        const int k=CellAt(Mid);
        if(k<0||H[k]<1.f) continue;
        const double Line=Render?Flood.SurfaceZ(Mid-Flood.Origin,k):
            j<4?FWaterQuad(k,Mid-Flood.Origin).Line(Flood,k).Level:Bed[k]+H[k];
        if(Section.Bottom>Line) continue;
        Mid.Z=(Section.Top+Section.Bottom)*.5;
        const double Half=FMath::Max(1.,(Section.Top-Section.Bottom)*.5);
        // A wave leaves at the speed of the skin cutting the surface.
        // Sample that same joint fraction for the film and the released
        // bow. Drag still acts at the centre of the immersed strip in Load.
        V Contact=Mid;
        if(j<4) {
            Contact.Z=FMath::Min(Section.Top,Line);
            // Beyond the surface band only submerged displacement remains.
            if constexpr(!Render) if(Line>Section.Top)
                Contact.Z=FMath::Lerp(Section.Top,Mid.Z,FMath::SmoothStep(0.,.65*Radius,Line-Section.Top));
        }
        FWaterLeg Link(Animal,Surface,j,Contact,Half,Radius);
        if(j<4) {
            // The film uses the finished pose. The next solver step
            // releases that same cut, before animation advances again.
            const auto& Trace=Flood.Hocks[HockSlot(S,Animal)];
            const auto& Cut=Trace.Cut[j];
            const auto& Pad=Animal.Pads[j];
            if(Trace.Step==S.Frame-(Render?0:1)&&Trace.Body.Get()==Animal.Body&&
                Cut.Seat.HasSameIndexAndSerialNumber(Pad.Support)&&
                (Cut.Seat.IsExplicitlyNull()||(Link.Support&&Cut.Tile==Pad.Instance))) {
                Link.BendRate=Cut.BendRate;
                // A submerged bend still takes drag. Only an exposed
                // section contributes to the pressure at the free surface.
                if(Line<=Section.Top) {
                    Link.BendStroke=Link.BendAt(Link.SurfaceShare);
                    Link.Velocity+=Link.BendStroke;
                }
            }
        }
        Visit(j,Mid,Link,Half,Radius,Covariance);
    }
    return true;
}

// The skin contact and the departing crest meet at the same ellipse.
double SectionRim(V C,V Out,double Radius)
{
    const double Den=C.Z*Out.X*Out.X-2.*C.Y*Out.X*Out.Y+C.X*Out.Y*Out.Y;
    const double Det=C.X*C.Z-C.Y*C.Y;
    return Den>1.e-6&&Det>0.?FMath::Clamp(FMath::Sqrt(2.*Det/Den),Radius*.58,Radius*1.65):Radius;
}

// Along an elliptical shin the foremost point is C n / sqrt(n C n)
// up to scale, where C is the surface covariance and n the stroke.
// Its offset across the projected beam divides the incoming strip
// between the flanks. A tip to the right leaves more water on the left.
double ShinBias(V Shape,V Axis)
{
    const V Side=Up^Axis;
    const V Along(Shape.X*Axis.X+Shape.Y*Axis.Y,Shape.Y*Axis.X+Shape.Z*Axis.Y,0.);
    const double Front=Along|Axis,Beam=Shape.X+Shape.Z-Front;
    if(Front<=1.e-6||Beam<=1.e-6||Shape.X*Shape.Z-Shape.Y*Shape.Y<=1.e-6) return 0.;
    return FMath::Clamp(-(Along|Side)/FMath::Sqrt(Front*Beam),-1.,1.);
}

void LiftRim(FFlood& Flood,V Entry,V Drift,double Age,double Radius,double Rise,double Depth,V Upstream,V Current,double BeamAspect=1.)
{
    const int Mouth=Flood.CellAt(Flood.Origin+Entry);
    if(Mouth<0||Flood.H[Mouth]<1.f||Flood.Bed[Mouth]>=1499.f) return;
    const double Wave=FMath::Sqrt(Flood.Gravity*FMath::Min(Depth,2.*Radius));
    Flood.Landings.Add_GetRef({Entry,Drift,float(Age),float(.48*Radius),float(.49*Rise),
        float(Wave),float(FMath::Sqrt(2.*Flood.Gravity*Rise)),Upstream,
        Upstream.IsZero()?V::ZeroVector:Drift-Current}).BeamAspect=BeamAspect;
}
}

double FFlood::PeelRise(V Top,double DepthCm) const
{
    // Use the same incompressible vertical flow that lifts a log.
    // Only the submerged part of the issued column can supply it.
    const double Half=.5*DepthCm;
    const V Middle=Top-Up*Half;
    const FWetSection Water(*this,Middle,Half,CellAt(Top));
    return Water.Wet*Water.VerticalCurrent(*this,Middle.Z,Half);
}

// Curl reads the last published waterline before it advances the arc.
// A fresh layer can start higher only on the rising, open source face.
// It must still supply the original velocity at that release height.
void FFlood::ReadFeed(FBreaker& Lip) const
{
    auto& Line=Lip.SupplyLine.GetValue();
    if(Lip.Age<=Line.Sampled) return;
    const double Duration=2.*Lip.HalfWidth/Lip.Throw.Size();
    if(Line.Sampled>=Duration) return;
    const V Run=Flat(Lip.Flow+Lip.Throw),Axis=Dir(Run);
    V Site=Lip.Foot+Lip.Flow*Lip.Age;
    const int Cell=CellAt(Site),Beyond=CellAt(Site+Axis*Width);
    double Level=0.;
    if(RunoutFraction(Cell)>0.f&&RunoutFraction(Beyond)>0.f) {
        Site.Z=SurfaceZ(Site-Origin,Cell);
        if(Site.Z>Lip.Foot.Z) {
            const double Head=Site.Z-SurfaceZ(Site-Origin+Axis*Width,Beyond);
            const double Speed=FMath::Max(.0,FWaterQuad(Cell,Site-Origin).Line(*this,Cell).Current|Axis);
            double Missing=Run.SizeSquared()+FMath::Square(Lip.Throw.Z)-Speed*Speed;
            if(Missing>0.) Missing-=FMath::Square(FMath::Clamp(PeelRise(Site,Lip.FeedDepth),0.,Lip.Throw.Z));
            // Use potential energy in the raised column to pay any
            // missing kinetic head first. Never enlarge the feed.
            const double Free=Site.Z-Lip.Foot.Z-FMath::Max(.0,Missing)/(2.*Gravity);
            Level=FMath::Max(.0,FMath::Min3(Free,Head,double(Lip.FeedDepth)));
        }
    }
    // Clamp the still attached end to the latest observation. Once a
    // row has left, neither later rises nor falling water can move it.
    constexpr int Last=FBreaker::Rows-1;
    const double Old=Line.Height[Last];
    for(int i=Last;i>0;--i) {
        const double Shed=Duration*i/Last;
        if(Shed<=Line.Sampled) break;
        Line.Height[i]=float(FMath::Lerp(Old,Level,FMath::Min(1.,(Shed-Line.Sampled)/(Lip.Age-Line.Sampled))));
    }
    Line.Sampled=Lip.Age;
}

V FFlood::FRing::FallingSlip(const FFlood& Flood,double Dt,double Fall) const
{
    // Point follows the free parcel. Sample the water under the
    // entrained root halfway through this step's descending interval.
    const V Root=Point+Drift*(Dt-.5*Fall)-Entrain(Age-.5*Fall,Flood.Gravity).Lag;
    const int Cell=Flood.CellAt(Flood.Origin+Root);
    if(Cell<0||Flood.H[Cell]<=1.f) return V::ZeroVector;
    // A nozzle's launch slip already paid the loss at rebound.
    // Only the carrying current changes under its falling rim.
    const V Current=FWaterQuad(Cell,Root).Line(Flood,Cell).Current;
    return Current+JetSlip.Get(V::ZeroVector)-Drift;
}

// A submerged foot cannot hit the free surface. Its shin still parts
// the current. Estimate the energy released as that motion changes at
// toe-off or touchdown, bounded by the local stagnation head.
void FFlood::ShinStroke(V At,V Motion,V Change,double Radius,V Covariance)
{
    const int Cell=CellAt(At);
    if(Cell<0||H[Cell]<2.f||Bed[Cell]>=1499.f) return;
    const auto Water=FWaterQuad(Cell,At-Origin).Line(*this,Cell);
    const V Slip=Flat(Motion)-Water.Current;
    const double Work=FMath::Min(Slip.SizeSquared(),FMath::Abs(Slip|Change));
    const double Depth=Water.Level-Water.Floor;
    const double Rise=FMath::Min3(.42*Work/(2.*Gravity),.64*Radius,.48*Depth);
    if(Rise<1.6) return;
    const V Axis=Dir(Slip);
    const V Entry=Flat(At-Origin)+Axis*SectionRim(Covariance,Axis,Radius);
    // Slip is normal to the upstream skin. The stagnating sheet
    // initially moves at the speed of that boundary.
    LiftRim(*this,Entry,Flat(Motion),0.,Radius,Rise,Depth,Axis,Water.Current);
}

void FFlood::WadingStep(FStreet& S,const FCreature& Animal,uint16 Changed,TConstArrayView<V> Previous,float Dt)
{
    if(Dt<=0.) return;
    // In a deep stroke the sole stays submerged through the entire turn.
    // Water closes behind the bent knee when the last bare skin disappears.
    if(PadInWater(*this,Animal)) {
        auto& Trace=Hocks[HockSlot(S,Animal)];
        const bool Follow=Trace.Step==S.Frame-1&&Trace.Body.Get()==Animal.Body;
        Trace.Body=Animal.Body;
        Trace.Step=S.Frame;
        const auto& Scan=S.LoadScan(Animal.Anatomy)[0];
        const auto& SkinFrame=Animal.Hide->GetComponentTransform();
        const double Scale=Animal.FreeRadius();
        for(int Leg=0;Leg<4;++Leg) {
            const auto Last=Trace.Cut[Leg];
            Trace.Cut[Leg]={};
            const uint16 Bit=1<<(6+Leg);
            const auto& Pad=Animal.Pads[Leg];
            const bool Planted=(Animal.SupportMask&Bit)!=0;
            if((Animal.Severed&(1<<Leg))||(Planted&&!Pad.Support.IsValid())||
                Scan.P.Num()!=Animal.Pose.Num()) continue;
            const V Sole=Animal.Feet[6+Leg];
            const int Under=CellAt(Sole);
            if(Under<0||H[Under]<2.f||Bed[Under]>=1499.f||(!Aperture.IsEmpty()&&Aperture[Under]<=0.f)||
                Sole.Z+.19*Scale>=SurfaceZ(Sole-Origin,Under)) continue;
            // Same patellar band as the leg solve, after skin contact.
            V Centre=V::ZeroVector;
            double Top=-DBL_MAX,Square=0.;
            int Count=0;
            for(const auto& Fibre:Scan.Calves[Leg]) {
                if(FMath::Abs(Scan.P[Fibre.Vertex].Z-.511)>.047) continue;
                const V Node=SkinFrame.TransformPosition(Animal.Pose[Fibre.Vertex]);
                Centre+=Node;
                Square+=Node.SizeSquared2D();
                Top=FMath::Max(Top,Node.Z);
                ++Count;
            }
            if(!Count) continue;
            Centre/=Count;
            const int Cell=CellAt(Centre);
            if(Cell<0||H[Cell]<2.f||Bed[Cell]>=1499.f||(!Aperture.IsEmpty()&&Aperture[Cell]<=0.f)) continue;
            const double Gap=Top-SurfaceZ(Centre-Origin,Cell);
            // Subtract the motion already supplied by the hip and foot.
            // Measure the bend in skin space so turning or translating
            // the entire limb cannot drive a second crest.
            auto& Cut=Trace.Cut[Leg];
            Cut={Centre,Gap,Top};
            if(Planted) {
                Cut.Seat=Pad.Support;
                Cut.Tile=Pad.Instance;
            }
            Cut.Bend=SkinFrame.InverseTransformPosition(Centre)-
                (V(Scan.Hips[Leg])+SkinFrame.InverseTransformPosition(Sole))*.5;
            // A loaded heel can stay fixed while its knee parts the water.
            // Rebase on each landing, step or change of supporting body.
            if(!Follow||Last.Top==-DBL_MAX||(Changed&Bit)||!Cut.Seat.HasSameIndexAndSerialNumber(Last.Seat)||
                Cut.Tile!=Last.Tile||V::DistSquared(Centre,Last.Centre)>FMath::Square(2.*Scale)) continue;
            Cut.BendRate=SkinFrame.TransformVector(Cut.Bend-Last.Bend)/Dt;
            // Footprint already spent the landing impulse. The hock's
            // separate dive and withdrawal belong only to a free leg.
            if(Planted||(Gap>0.)==(Last.Clearance>0.)) continue;
            const double Radius=FMath::Sqrt(FMath::Max(0.,Square/Count-Centre.SizeSquared2D()));
            if(Gap>0.) {
                // The toe can stay buried for the full stroke. Shed only on
                // a rising section, timed by the two actual waterlines.
                if(Centre.Z>Last.Centre.Z&&Top>Last.Top&&Top-Last.Top<2.*Scale)
                    ShedFilm(Flat(Last.Centre)+Up*Last.Top,Flat(Centre)+Up*Top,
                        Radius,Dt,V::ZeroVector,-Last.Clearance);
                continue;
            }
            if(Centre.Z>=Last.Centre.Z) continue;
            // The moving waterline times the closure. A rising wave
            // cannot add energy to the measured descent of the skin.
            const V Velocity=(Centre-Last.Centre)/Dt;
            const double Closing=FMath::Min(-Velocity.Z,(Last.Clearance-Gap)/Dt);
            const double Rise=FMath::Min3(.5*Closing*Closing/Gravity,.64*Radius,.48*H[Cell]);
            if(Rise<1.6) continue;
            const V Current=FWaterQuad(Cell,Centre-Origin).Line(*this,Cell).Current;
            const double Age=-Gap*Dt/(Last.Clearance-Gap);
            const V ReturnFlow=Current-Flat(Velocity);
            LiftRim(*this,Flat(Centre-Origin)+ReturnFlow*Age,Current,Age,Radius,Rise,H[Cell],Dir(ReturnFlow),Current);
        }
    }
    if(!(Changed&0x3c0)) return;
    WaterSections<true>(*this,S,Animal,[&](int Leg,V At,const FWaterLeg& Link,double Half,double Radius,V Covariance) {
        const int Pad=Leg+6;
        if(Leg==4||!(Changed&(1<<Pad))||!Previous.IsValidIndex(Pad)) return;
        const double Level=SurfaceZ(At-Origin,CellAt(At));
        if(FMath::Abs(At.Z-Level)>Half||Level<FMath::Max(Link.Foot.Z,Previous[Pad].Z)+Radius) return;
        const V Travel=Link.Foot-Previous[Pad];
        if(Travel.SizeSquared()>FMath::Square(2.*Animal.FreeRadius())) return;
        const double Span=Link.Hip.Z-Link.Foot.Z;
        if(Span<=1.) return;
        const double Share=FMath::Clamp((Link.Hip.Z-Level)/Span,0.,1.);
        const V Hip=Animal.Body->GetPhysicsLinearVelocityAtPoint(Link.Hip);
        const V Ground=Link.Support&&Link.Support->IsSimulatingPhysics()?
            Link.Support->GetPhysicsLinearVelocityAtPoint(Link.Foot):V::ZeroVector;
        ShinStroke(At,FMath::Lerp(Hip,Travel/Dt,Share),(Travel/Dt-Ground)*Share,Radius,Covariance);
    });
}

static TOptional<double> CutFaceGap(const FFlood& Flood,V Disk)
{
    const int Cell=Flood.CellAt(Disk);
    if(Cell<0||Flood.H[Cell]<=1.f||Flood.Bed[Cell]>=1499.f||
        (!Flood.Aperture.IsEmpty()&&Flood.Aperture[Cell]<=0.f)) return {};
    return Disk.Z-Flood.SurfaceZ(Disk-Flood.Origin,Cell);
}

// Finish the shared spray batch against the same post-physics pose
// as the contact ridges. Free droplets have already flown this step.
void FFlood::DrawContacts(FStreet& S)
{
    if(!Sheet||P.IsEmpty()) return;
    if(Mist&&!CutFilms.IsEmpty()) DrawSpray(S);
    else if(Mist&&Sprays.IsEmpty()&&Mist->IsVisible()) Mist->SetVisibility(false);
    const auto* Existing=Sheet->GetProcMeshSection(5);
    const bool Init=!Existing||Existing->ProcVertexBuffer.IsEmpty();
    const double Begin=FPlatformTime::Seconds();
    constexpr int Max=28,Across=21,Along=7,Count=Max*Across*Along;
    struct FContactLip {
        V Point,Axis,Flow,Covariance;
        double Radius,Pressure,Speed;
        V Span=V::ZeroVector,Linear=V::ZeroVector,Spin=V::ZeroVector;
        double IncidentHead=0.,Belly=0.,Back=0.,LiftSpeed=0.;
        V CutGrade=V::ZeroVector;
        double CutDepth=0.;
    };
    TArray<FContactLip,TInlineAllocator<Max>> Wet;
    UPrimitiveComponent* TimberFace[Max]{};
    auto Section=[&](V At,V Velocity,double Half,double Radius,V Covariance,UPrimitiveComponent* Beam=nullptr,double Cap=0.) {
        const int i=CellAt(At);
        if(i<0||H[i]<3.||Wet.Num()>=Max) return;
        const V Local=Flat(At-Origin);
        const double Level=SurfaceZ(Local,i);
        const double Depth=Level-At.Z+Half;
        if(Depth<1.||Depth>2.*Half+.25*Radius) return;
        if(Beam) Velocity=Beam->GetPhysicsLinearVelocityAtPoint(At);
        const FWetSection Water(*this,At,Half,i,Cap);
        const V Current=Water.Wet>0.?Water.Flow:V(Qx[i],Qy[i],0.)/H[i];
        const V Relative=Flat(Velocity)-Current;
        const double Impact=FMath::Max(.0,Water.SurfaceRate(*this,Velocity)-Velocity.Z);
        const double Pressure=FMath::Min3((Relative.SizeSquared()+.7*Impact*Impact)/(2.*Gravity),
            .76*FMath::Min(Depth,double(H[i])),.94*Radius);
        if(Pressure<1.25) return;
        const V Axis=Relative.GetSafeNormal(1.e-6,V::ForwardVector);
        Wet.Add({Local,Axis,Current,Covariance,Radius,Pressure,Relative.Size()});
        Wet.Last().IncidentHead=(Relative.SizeSquared()+Impact*Impact)/(2.*Gravity);
    };
    int Chests=0;
    auto Wader=[&](const FCreature& Animal) {
        if(Animal.Body&&V::DistSquared2D(Animal.Pos(),S.Camera)<FMath::Square(2350.))
            WaterSections<true>(*this,S,Animal,[&](int Leg,V At,const FWaterLeg& Link,double Half,double Radius,V Covariance) {
                const int First=Wet.Num();
                Section(At,Link.Velocity,Half,Radius,Covariance);
                if(Leg==4&&Wet.Num()>First) {
                    Wet.Last().Belly=At.Z-Half;
                    Wet.Last().Back=At.Z+Half;
                    ++Chests;
                }
            });
    };
    Wader(S.Player);Wader(S.Rival);Wader(S.Scout);
    const int Shins=Wet.Num()-Chests;
    WetMasts(*this,S,[&](int i,V At,double Radius,double,double Depth,bool Exposed) {
        if(!Exposed||V::DistSquared2D(At,S.Camera)>FMath::Square(2000.)) return;
        At.Z=SurfaceZ(At-Origin,i);
        Section(At,V::ZeroVector,FMath::Min(Depth,2.*Radius),Radius,V::ZeroVector);
    });
    // Compare the actual rolled cylinder against the displaced film.
    // Log both endpoints and the centre beside their buoyancy samples.
    if(S.SurgeRun&&!S.ProfileRun&&S.Frame%3==0) for(const auto& [M,Part]:S.Parts) {
        if(Part.Kind!=FPart::Loose||Part.Finish!=TEXT("log")||Part.Size.Z<2.*Part.Size.X||
            V::DistSquared2D(M->Bounds.Origin,S.Player.Pos())>1440.*1440.) continue;
        const FWaterHull Hull(M);
        if(!Hull.Ends) continue;
        const V Axis=M->GetComponentTransform().GetUnitAxis(EAxis::Z);
        const V Rim=V::VectorPlaneProject(Up,Axis).GetSafeNormal()*(.5*Part.Size.X);
        for(int Sign:{-1,0,1}) {
            const V Base=Hull.Centre+Axis*(.5*Part.Size.Z*Sign);
            const V Low=Base-Rim;
            const int Cell=CellAt(Low);
            if(Cell<0||H[Cell]<1.f) continue;
            const V Sample=Hull.Section(Sign*Hull.Ends);
            const FWetSection Water(*this,Sample,Hull.Half,CellAt(Sample),Hull.Cap);
            const V Motion=M->GetPhysicsLinearVelocityAtPoint(Sample);
            const V Sight=S.Lens.UnrotateVector(Base-S.Camera);
            const auto AxisFlow=FWaterQuad(Cell,Low-Origin).Line(*this,Cell);
            UE_LOG(LogTemp,Display,TEXT("Timber level %d id %u end %d view %.0f %.0f wet %.3f radius %.1f half %.1f gap %.1f centre %.1f vz %.1f slip %.1f line %.1f"),
                S.Frame-48,M->GetUniqueID(),Sign,Sight.X,Sight.Y,Water.Wet,Rim.Z,Hull.Half,
                Low.Z-SurfaceZ(Low-Origin,Cell),Base.Z-Bed[Cell]-H[Cell],Motion.Z,Flat(Motion-Water.Flow).Size(),
                Base.Z-AxisFlow.Level);
            // A log broadside to the camera can be moving end first
            // relative to the water. Read both streamlines at that cut
            // and subtract the shear already arriving one cell ahead.
            if(Sign&&Axis.SizeSquared2D()>.01&&FParse::Param(FCommandLine::Get(),TEXT("WaterSight"))) {
                const V CapOut=Dir(Axis)*Sign,Flank=Up^CapOut;
                const V Nose=Base+CapOut*(Part.Size.X*.1);
                const V AheadPoint=Nose+CapOut*Width;
                const V RimStep=Flank*(.5*Part.Size.X+.5*Width);
                auto RecordDisk=[&]() {
                    for(V Site:{Base,Nose,AheadPoint,AheadPoint+CapOut*Width,Nose-RimStep,Nose+RimStep,
                        AheadPoint-RimStep,AheadPoint+RimStep}) {
                        const int Probe=CellAt(Site);
                        if(Probe<0||H[Probe]<=1.f||Bed[Probe]>=1499.f||
                            (!Aperture.IsEmpty()&&Aperture[Probe]<=0.f)) return;
                    }
                    auto AtDisk=[&](V Site){
                        const int Probe=CellAt(Site);
                        return FWaterQuad(Probe,Site-Origin).Line(*this,Probe);
                    };
                    const auto Disk=AtDisk(Base);
                    const double Cover=CylinderBelow(Disk.Level-Base.Z,Rim.Z,Rim.Z)-
                        CylinderBelow(Disk.Floor-Base.Z,Rim.Z,Rim.Z);
                    if(Cover<=0.||Cover>=1.) return;
                    const V Relative=Flat(M->GetPhysicsLinearVelocityAtPoint(Base))-Disk.Current;
                    const double LeftTurn=(AtDisk(AheadPoint-RimStep).Current-AtDisk(Nose-RimStep).Current)|Flank;
                    const double RightTurn=(AtDisk(Nose+RimStep).Current-AtDisk(AheadPoint+RimStep).Current)|Flank;
                    auto WaveAt=[&](V Site){return SurfaceZ(Site-Origin,CellAt(Site));};
                    const double BowHeight=WaveAt(Nose)-2.*WaveAt(AheadPoint)+WaveAt(AheadPoint+CapOut*Width);
                    UE_LOG(LogTemp,Display,TEXT("Timber disk %d id %u end %d view %.0f %.0f wet %.3f entry %.2f slip %.2f head %.2f left %.2f right %.2f"),
                        S.Frame-48,M->GetUniqueID(),Sign,Sight.X,Sight.Y,Cover,Relative|CapOut,Relative.Size(),
                        BowHeight,LeftTurn,RightTurn);
                };
                RecordDisk();
            }
            // Compare the actual upstream and lee faces with the
            // surrounding slope. Sample the outgoing fluid beyond
            // each disk, in the same frame and direction as the wood.
            if(!Sign||Water.Wet<=0.||Water.Wet>=1.||Axis.SizeSquared2D()<.01||
                !FParse::Param(FCommandLine::Get(),TEXT("WaterSight"))) continue;
            const V Side=Dir(Up^Axis),End=Dir(Axis)*Sign,Slip=Flat(Motion-Water.Flow);
            const double CrossSpeed=Slip|Side;
            const V Offset=Side*(FMath::Sign(CrossSpeed)*.56*Part.Size.X);
            const V Tip=Base+End*(.5*Part.Size.X+.5*Width);
            const int Mouth=CellAt(Tip);
            auto Valid=[&](int Face) {
                return Face>=0&&H[Face]>1.f&&Bed[Face]<1499.f&&(Aperture.IsEmpty()||Aperture[Face]>0.f);
            };
            if(!Valid(Mouth)||!Valid(CellAt(Sample+Offset))||!Valid(CellAt(Sample-Offset))||
                !Valid(CellAt(Sample+Offset*3.))||!Valid(CellAt(Sample-Offset*3.))) continue;
            auto Height=[&](V Site){return SurfaceZ(Site-Origin,CellAt(Site));};
            const double Near=Height(Sample+Offset)-Height(Sample-Offset);
            const double Background=(Height(Sample+Offset*3.)-Height(Sample-Offset*3.))/3.;
            const V Outflow=FWaterQuad(Mouth,Tip-Origin).Line(*this,Mouth).Current;
            UE_LOG(LogTemp,Display,TEXT("Timber route %d id %u end %d view %.0f %.0f wet %.3f normal %.2f slip %.2f head %.2f residual %.2f turn %.2f exit %.2f"),
                S.Frame-48,M->GetUniqueID(),Sign,Sight.X,Sight.Y,Water.Wet,FMath::Abs(CrossSpeed),Slip.Size(),
                Near,Near-Background,(Outflow-Water.Flow)|End,(Outflow-M->GetPhysicsLinearVelocityAtPoint(Base))|End);
        }
    }
    if(Shins||Chests||!Bows.IsEmpty()||!CutFilms.IsEmpty()) for(const auto& [M,Part]:S.Parts) {
        if(!WaterDebris(Part)||Part.Size.GetMax()<=WakeSpanCm||
            V::DistSquared2D(M->Bounds.Origin,S.Camera)>FMath::Square(2000.)||!M->IsSimulatingPhysics()) continue;
        const FWaterHull Hull(M);
        if(!Hull.Ends||Hull.Radius>Width*.66) continue;
        // A floating cylinder meets the wave all along the wetted
        // generator. Join the two end patches at the centre, tracing
        // both sides and the end face with the existing vertex budget.
        const V Span=Hull.Arm*(Hull.Ends+.5);
        if(Hull.Cap>1.&&Span.Size2D()>Hull.Radius) {
            const V Linear=M->GetPhysicsLinearVelocityAtPoint(Hull.Centre);
            const V Spin=M->GetPhysicsAngularVelocityInRadians();
            const double Radius=Hull.Cap*Span.Size()/Span.Size2D();
            for(int End:{-1,1}) {
                if(Wet.Num()>=Max) break;
                bool Touching=false;
                // The leading disk lies half a station beyond the last
                // buoyancy sample. It can meet the water first.
                for(int s=0;s<=Hull.Ends+1;++s) {
                    const bool Face=s>Hull.Ends;
                    const V Mid=Face?Hull.Centre+Span*End:Hull.Section(s*End);
                    const int Cell=CellAt(Mid);
                    if(Cell<0||H[Cell]<1.f) continue;
                    if(FMath::Abs(SurfaceZ(Mid-Origin,Cell)-Mid.Z)<(Face?Hull.Cap:Hull.Half)) {Touching=true;break;}
                }
                if(!Touching) continue;
                Wet.Add({Hull.Centre-Origin,Dir(Span)*End,V::ZeroVector,V::ZeroVector,
                    Radius,0.,0.,Span*End,Linear,Spin});
                if(Part.Finish==TEXT("log")) TimberFace[Wet.Num()-1]=M;
                // A cut can leave the water as the wave recedes, even if
                // the wood is level. Compare the same two axis points so
                // rolling the grain alone cannot lift a sheet.
                const auto* History=CutFilms.Find(M);
                if(!History||History->Interval<=0.f||!History->FaceGap[End>0].IsSet()) continue;
                const V PriorEnd=History->Centre+History->Rotation.GetAxisZ()*(End*Span.Size());
                const V Disk=Hull.Centre+Span*End;
                const V Speed=Linear+(Spin^(Span*End));
                if(V::DistSquared(Disk-PriorEnd,Speed*History->Interval)>Radius*Radius) continue;
                const auto Gap=CutFaceGap(*this,Disk);
                if(!Gap.IsSet()) continue;
                const double ExitRate=(*Gap-*History->FaceGap[End>0])/History->Interval;
                if(ExitRate<=0.) continue;
                double PriorDepth=0.;
                for(int j=0;j<FCutFilm::Sectors;++j)
                    PriorDepth=FMath::Max(PriorDepth,double(History->Depth[j+(End>0?FCutFilm::Sectors:0)]));
                // The strip also checks the instantaneous relative flow.
                Wet.Last().LiftSpeed=FMath::Min(ExitRate,FMath::Sqrt(2.*Gravity*PriorDepth));
            }
            if(Wet.Num()>=Max) break;
            continue;
        }
        for(int End=-1;End<=1;End+=2) {
            // The crest projects beyond its centre by a beam radius.
            // Keep its base on the same section that bears the force.
            const V At=Hull.Section(End*Hull.Ends);
            const V Axis=Dir(Hull.Arm);
            const double Run=FMath::Max(1.,.5*Hull.Arm.Size2D());
            const double Beam=Hull.Radius*Hull.Radius/FMath::Max(1.,.5*Hull.Arm.Size());
            const V Covariance=(V(1.,0.,1.)*(Beam*Beam)+
                V(Axis.X*Axis.X,Axis.X*Axis.Y,Axis.Y*Axis.Y)*(Run*Run-Beam*Beam))*.5;
            Section(At,V::ZeroVector,Hull.Half,Hull.Radius,Covariance,M,Hull.Cap);
        }
        if(Wet.Num()>=Max) break;
    }
    if(Wet.IsEmpty()) {
        if(!Init&&Sheet->IsMeshSectionVisible(5)) Sheet->SetMeshSectionVisible(5,false);
        return;
    }
    TArray<V> MeshPoints,Direction;
    TArray<FColor> Tint;
    TArray<FVector2D> ST;
    TArray<int32> Index;
    TArray<FVector2D> LiftCm;
    TArray<FProcMeshTangent> FilmAxes;
    FilmAxes.SetNum(Count);
    LiftCm.SetNumZeroed(Count);
    MeshPoints.Init(Wet[0].Point,Count);
    Direction.Init(Up,Count);
    Tint.Init(FColor(0,128,128,0),Count);
    ST.SetNumZeroed(Count);
    if(Init) {
        Index.Reserve(Max*(Across-1)*(Along-1)*6);
        for(int k=0;k<Max;k++)
            for(int y=1;y<Along;y++) for(int x=1;x<Across;x++) {
                int i=(k*Along+y)*Across+x;
                // Columns follow the rim and rows travel outward.
                // This basis is the reverse of the main sheet's XY
                // grid. Keep the same top face toward the camera.
                Index.Append({i-Across-1,i-Across,i-1,i-Across,i,i-1});
            }
    }
    const bool Audit=S.SurgeRun&&!S.ProfileRun&&S.Frame%3==0;
    // All body poses and velocities are already captured. Each
    // worker reads the completed flood and owns one disjoint film.
    // Upload once and keep the audit in body order on this thread.
    struct FFilmRead {
        int Samples,Lifts,Hidden;
        double SumLift,TopLift,SumAlpha;
    };
    FFilmRead Reads[Max]{};
    const auto Lens=S.Lens;
    const V Camera=S.Camera;
    ParallelFor(TEXT("WaterContacts"),Wet.Num(),3,[this,&Wet,&MeshPoints,&Direction,&ST,&Tint,
        &LiftCm,&FilmAxes,&Reads,Audit,Lens,Camera](int Strip) {
        const int Id=Strip*Across*Along;
        auto& Patch=Wet[Strip];
        const V Side=Up^Patch.Axis;
        const bool Cylinder=!Patch.Span.IsZero();
        const V LogAxis=Cylinder?Patch.Span.GetSafeNormal():V::ZeroVector;
        const V Rise=Cylinder?(LogAxis^Side):Up;
        const double Phase=Seconds*9.3+Patch.Point.X*.014+Patch.Point.Y*.018;
        const double Cap=Rise.Z*Patch.Radius;
        // The two flanks use the same seven spans. The six remaining
        // intervals wrap the cut face at the last station. Both sides
        // of a station share the intersection with the sloping water.
        constexpr int Last=(Across-1)*7/20;
        struct FStation {V Site,Motion,Current,Normal,Chord;double Range,Cut,Rim,Peel,Ripple;};
        FStation Line[Last+1];
        if(Cylinder) for(int s=0;s<=Last;++s) {
            const V Arm=Patch.Span*(double(s)/Last);
            const V Site=Patch.Point+Arm;
            const int Cell=CellAt(Origin+Site);
            const double Level=Cell>=0&&H[Cell]>1.f?SurfaceZ(Site,Cell):Site.Z-Cap;
            // Project the water plane onto the disk. Its cut is a
            // chord perpendicular to the change in clearance. A level
            // chord across a sloping wave leaves one end in mid-air.
            auto Grade=[&](V Axis) {
                const V Delta=Flat(Axis)*Patch.Radius;
                if(Delta.SizeSquared()<.01) return 0.;
                auto Height=[&](V At) {
                    const int Face=CellAt(Origin+At);
                    return Face>=0&&H[Face]>1.f?SurfaceZ(At,Face):Level;
                };
                return .5*(Height(Site+Delta)-Height(Site-Delta));
            };
            const double Vertical=Cap-Grade(Rise),Lateral=Grade(Side);
            const double Range=FMath::Sqrt(Vertical*Vertical+Lateral*Lateral);
            const V Normal=Range>1.e-5?(Rise*Vertical-Side*Lateral)/Range:Rise;
            const V Chord=Range>1.e-5?(Side*Vertical+Rise*Lateral)/Range:Side;
            const double Cut=FMath::Clamp((Level-Site.Z)/FMath::Max(1.e-5,Range),-1.,1.);
            const double Rim=Patch.Radius*FMath::Sqrt(1.-Cut*Cut);
            // After physics the cut and sheet have both moved. Save
            // this chord for the wet material on the same visible disk.
            if(s==Last&&FMath::Abs(Cut)<1.&&Cell>=0&&H[Cell]>1.f&&Bed[Cell]<1499.f&&
                (Aperture.IsEmpty()||Aperture[Cell]>0.f)) {
                Patch.CutGrade=Side*Lateral-Rise*Vertical;
                Patch.CutDepth=Level-Site.Z;
            }
            const FWetSection Water(*this,Origin+Site,Cap,Cell,Cap);
            const V Motion=Patch.Linear+(Patch.Spin^Arm);
            const V Current=Water.Flow+Up*Water.SurfaceRate(*this,Motion);
            Line[s]={Site,Motion,Current,Normal,Chord,Range,Cut,Rim,
                Water.Wet>0.?FMath::SmoothStep(.0,.32*Patch.Radius,Rim):0.,
                FMath::Sin(Phase+Arm.X*.102+Arm.Y*.067)};
        }
        const int k=CellAt(Origin+Patch.Point);
        const double Mid=k>=0?SurfaceZ(Patch.Point,k):Patch.Point.Z;
        int Samples=0,Lifts=0,Hidden=0;
        double SumLift=0.,TopLift=0.,SumAlpha=0.;
        // Only the upstream film climbs the skin. On the lee side
        // it separates and joins the wake in the moving sheet.
        for(int x=0;x<Across;x++) {
            const double Cross=2.*x/(Across-1)-1.;
            V Out,Skim,Near,Far;
            double Ripple,Peel,Pressure;
            double BaseLevel=Mid,Overtop=0.,Available=0.,Inset=0.;
            if(Cylinder) {
                const auto& [Site,Motion,Current,Normal,Tangent,Range,Cut,Rim,Weight,PhaseWave]=Line[FMath::Min3(x,Across-1-x,Last)];
                const double Wing=FMath::Clamp(Cross/.3,-1.,1.);
                const V Edge=Site+Normal*(Cut*Patch.Radius)+Tangent*(Wing*Rim);
                const V Contact=Flat(Edge);
                // Use the physical face normal to select the upstream
                // side. Rolling about the long axis cannot add head.
                // The two rim stations touch both the disk and the
                // barrel. Divide the incoming stream at their bisector.
                const double Facing=1.-FMath::SmoothStep(.2,.4,FMath::Abs(Cross));
                Out=Dir(Patch.Axis*Facing+Side*(Wing*(1.-Facing)));
                // A turning cut advances on one edge and recedes on the other.
                // Only its axial velocity crosses the disk. Rotation about
                // the shaft is tangent to the barrel and cannot lift water.
                const V AxialSlip=Facing>0.?LogAxis*((Patch.Spin^(Edge-Site))|LogAxis):V::ZeroVector;
                const V Relative=Motion+AxialSlip-Current;
                const double Incident=FMath::Max(.0,Relative|Out);
                const double Entry=FMath::Max(.0,Current.Z-Motion.Z);
                // The wet strip can climb only as fast as the cut separates
                // from the moving sheet. Keep the larger attached rise without
                // crediting this work to the outward launch or the bulk flow.
                const double Lift=FMath::Clamp(Motion.Z-Current.Z,.0,Patch.LiftSpeed);
                const double Head=FMath::Max(Incident*Incident+.7*Entry*Entry,Facing*Lift*Lift)/(2.*Gravity);
                // At each shoulder the bisector sets the attached rise,
                // but the advancing disk feeds the turn. Use one incoming
                // head. Only the remainder after the climb can leave the rim.
                const double FeedSpeed=(x==Last||x==Across-1-Last)?FMath::Max(Incident,Relative|Patch.Axis):Incident;
                Peel=Weight;
                Available=Peel*(FeedSpeed*FeedSpeed+Entry*Entry)/(2.*Gravity);
                Pressure=Peel*FMath::Min3(Head,.76*Range*(1.+Cut),.94*Patch.Radius);
                Skim=Current+Out*Incident;
                Ripple=PhaseWave;
                // The climbing sheet meets the cylinder at its
                // raised waterline. The chord widens below the axle
                // and narrows above it. A fixed rim left a gap as
                // the water rose over a partly submerged log.
                const int Mouth=CellAt(Origin+Contact);
                if(Mouth>=0&&H[Mouth]>1.f) BaseLevel=SurfaceZ(Contact,Mouth);
                else Peel=0.;
                const double Reach=Range*Cut+(BaseLevel-Edge.Z)+Pressure-.24;
                double Climb=FMath::Clamp(Reach/FMath::Max(1.e-5,Range),-1.,1.);
                // The initial chord follows the tangent plane at the
                // axle. Refine it against the displaced film at the
                // actual cut. Keep the closest supported point if a
                // steep crest bends back across the rim.
                double Best=DBL_MAX,Floor=-1.,Ceiling=1.;
                Near=Contact;
                for(int Pass=0;Pass<4;Pass++) {
                    const double Chord=Patch.Radius*FMath::Sqrt(1.-Climb*Climb);
                    const V Root=Site+Normal*(Climb*Patch.Radius)+Tangent*(Wing*Chord);
                    const V Test=Flat(Root)-Out*(.01*Chord);
                    const int Face=CellAt(Origin+Test);
                    if(Face<0||H[Face]<=1.f) break;
                    const double Level=SurfaceZ(Test,Face);
                    const double Gap=Level+Pressure-.24-Root.Z;
                    const bool Over=Climb>=1.&&Gap>=0.;
                    if(Climb<=-1.&&Gap<=0.) {Peel=0.;break;}
                    if(Over||FMath::Abs(Gap)<Best) {
                        Best=FMath::Abs(Gap);
                        Near=Test;
                        BaseLevel=Level;
                        Overtop=Over?Gap:0.;
                    }
                    if(Over||Best<.05||Peel<=0.||Pressure<=.5) break;
                    if(Gap>0.) Floor=Climb;
                    else Ceiling=Climb;
                    const double Next=Climb+Gap/FMath::Max(1.e-5,Range);
                    Climb=((Next<=Floor&&Floor>-1.)||(Next>=Ceiling&&Ceiling<1.))?
                        .5*(Floor+Ceiling):FMath::Clamp(Next,Floor,Ceiling);
                }
                if(Best==DBL_MAX) Peel=0.;
                Far=Contact+Out*(Patch.Radius*(1.12+.27*Ripple));
                Far+=Out*FMath::Max(.0,.54*Patch.Radius-((Far-Near)|Out));
            } else {
                const double Angle=FMath::Clamp(Cross/.6,-1.,1.)*(.5*PI);
                const double Forward=FMath::Cos(Angle);
                Out=Patch.Axis*Forward+Side*FMath::Sin(Angle);
                const double Trail=FMath::Max(.0,(FMath::Abs(Cross)-.6)/.4);
                const double Travel=Trail*FMath::Min(3.8*Patch.Radius,.16*Patch.Speed);
                Ripple=.64*FMath::Cos(Phase+Cross*13.-Trail*6.)+.36*FMath::Sin(Phase*1.76-Cross*9.-Trail*7.);
                Peel=1.-FMath::SmoothStep(.07,1.,Trail);
                Available=Patch.IncidentHead*Peel*(.49+.51*Forward);
                Pressure=FMath::Min(Available,Patch.Pressure*Peel*(.49+.51*Forward)*(.88+.29*Ripple));
                // Cancel the normal part of the incoming flow, leaving
                // two streams tangential to the skin. Their edges separate
                // and widen as they pass into the advected wake.
                Skim=Patch.Flow+Out*(Forward*Patch.Speed);
                const V Centre=Patch.Point-Patch.Axis*Travel+Out*(Travel*(.19+.13*Ripple));
                // A sloped leg cuts an ellipse through the surface. Recover
                // the directional radius of that section from its moments.
                const double Rim=SectionRim(Patch.Covariance,Out,Patch.Radius);
                Inset=Rim*.16;
                Near=Centre+Out*(Rim*.84);
                Far=Centre+Out*(Rim+Patch.Radius*(1.12+.27*Ripple)+Travel*.32);
            }
            const int A=CellAt(Origin+Near),B=CellAt(Origin+Far);
            const bool Valid=A>=0&&B>=0&&H[A]>1.&&H[B]>1.;
            const double Low=Valid?(Cylinder?BaseLevel:SurfaceZ(Near,A)):Mid;
            const double High=Valid?SurfaceZ(Far,B):Mid;
            if(Patch.Back>Patch.Belly) {
                // The broad pressure face was already lifted by WakeSection.
                // Only the remaining incident head can run up the chest.
                // At each shoulder follow the local waterline until the
                // underside clears the wave or the back submerges.
                const double Depth=Low-Patch.Belly,Freeboard=Patch.Back-Low;
                Peel*=FMath::SmoothStep(.0,.16*Patch.Radius,FMath::Min(Depth,Freeboard));
                Available=FMath::Max(.0,Available-FMath::Max(.0,Low-High));
                Pressure=FMath::Max(.0,FMath::Min3(FMath::Min(Available,Pressure),.76*Depth,Freeboard));
            }
            const double Span=FMath::Max(1.,V::Dist2D(Far,Near));
            const double FilmOffset=Cylinder?.24:1.1;
            const auto Attached=[](double U){return (1.-U)*(1.-U)*(1.+1.6*U);};
            // Turn only the kinetic head left after the water climbs
            // the skin into a free lip. The inner part of a leg strip
            // lies inside the ellipse. Launch at the actual skin.
            double ThrowHead=0.,LaunchZ=0.;
            // The torso releases its remaining head as a pair of
            // travelling shoulders in WakeSection. Keep this strip
            // attached to the skin, without a second outward launch.
            if(Patch.Back<=Patch.Belly&&Valid&&Peel>0.&&Available>Pressure&&Span>Inset&&Pressure>FilmOffset+Overtop) {
                const V Edge=FMath::Lerp(Near,Far,Inset/Span);
                const int Cell=CellAt(Origin+Edge);
                if(Cell>=0&&H[Cell]>1.f&&Bed[Cell]<1499.f) {
                    const double Waterline=SurfaceZ(Edge,Cell);
                    LaunchZ=Waterline+Pressure*Attached(Inset/Span)-FilmOffset-Overtop;
                    // Equal outward and vertical kinetic energy gives
                    // z(x)=z0+x-x^2/(2h). Limit range so the lip returns
                    // to the receiving water inside this wet strip.
                    const double Reach=Span-Inset;
                    if(LaunchZ>Waterline) ThrowHead=FMath::Min3(Available-Pressure,.48*H[Cell],
                        .5*Reach*Reach/(Reach+FMath::Max(.0,LaunchZ-High)));
                }
            }
            for(int y=0;y<Along;y++) {
                const double U=double(y)/(Along-1);
                const double Crest=Attached(U);
                const int j=Id+x+y*Across;
                V At=FMath::Lerp(Near,Far,U);
                // If the flow overtops, it leaves the upper tangent
                // before falling back into the approaching sheet.
                const double Detach=FMath::Min(1.,U*2.);
                double Support=FMath::Lerp(Low,High,U);
                bool WetFilm=Valid;
                // Short shin and post films also cross displaced waves.
                // Measure their thickness from the underlying triangles.
                if(Valid&&y>0&&y+1<Along) {
                    const int Foot=CellAt(Origin+At);
                    WetFilm=Foot>=0&&H[Foot]>1.f&&Bed[Foot]<1499.f;
                    if(WetFilm) Support=SurfaceZ(At,Foot);
                }
                At.Z=Support+Pressure*Crest-FilmOffset-Overtop*(1.-Detach*Detach*(3.-2.*Detach));
                double Slope=(High-Low-Pressure*(1.-U)*(.4+4.8*U)+12.*Overtop*Detach*(1.-Detach))/Span;
                V Transport=Skim;
                const double Run=U*Span-Inset;
                if(!WetFilm) ThrowHead=0.;
                if(Run>0.&&ThrowHead>0.) {
                    const double FlightZ=LaunchZ+Run*(1.-.5*Run/ThrowHead);
                    if(FlightZ>At.Z&&FlightZ>Support) {
                        At.Z=FlightZ;
                        Slope=1.-Run/ThrowHead;
                        Transport+=Out*FMath::Sqrt(Gravity*ThrowHead);
                    } else ThrowHead=0.;
                }
                MeshPoints[j]=At;
                // The climbing film adds only the aerated thickness
                // above its supporting waterline, never the entire
                // optical depth down to the road behind it.
                LiftCm[j].X=FMath::Max(.0,At.Z-Support);
                Direction[j]=(Up-Out*Slope).GetSafeNormal(1.e-6,Up);
                ST[j]=FVector2D(At.X,At.Y)*.0026;
                // The bulk already reflects and absorbs the submerged
                // water. Only expose the part of the lip above it.
                const double Exposed=FMath::SmoothStep(.0,.35,LiftCm[j].X);
                // Coverage ends at the intersection with the sheet.
                // The shader uses the exposed thickness to attenuate
                // the light. Fading by head here too erased thin rims.
                const double Film=WetFilm?Peel*(1.-U*U)*Exposed:0.;
                auto Flow=[](double Speed){return uint8(FMath::Clamp(128.+Speed*.127,1.,255.));};
                Tint[j]=FColor(FMath::Clamp(Crest*177.+Ripple*81.,0.,255.),Flow(Transport.X),Flow(Transport.Y),225*Film);
                if(Audit&&Cylinder&&y==1&&Valid) {
                    const V Sight=Lens.UnrotateVector(Origin+At-Camera);
                    if(Sight.X<=FMath::Abs(Sight.Y)) continue;
                    ++Samples;
                    const int Face=CellAt(Origin+At);
                    if(Face<0||Film<=0.) continue;
                    const double Lift=At.Z-SurfaceZ(At,Face);
                    if(Lift<=.0) continue;
                    ++Lifts;
                    // The lens can see the lifted ridge only if the
                    // camera segment misses the finite cylinder.
                    const V Ray=Camera-Origin-At,Bias=At-Patch.Point;
                    const double Length=Patch.Span.Size();
                    const V Tangent=Patch.Span/Length;
                    const double Z=Bias|Tangent,D=Ray|Tangent;
                    double A0=0.,A1=1.;
                    if(FMath::Abs(D)>1.e-6) {
                        const double T=-Z/D,WidthT=Length/FMath::Abs(D);
                        A0=FMath::Max(.0,T-WidthT);
                        A1=FMath::Min(1.,T+WidthT);
                    } else if(FMath::Abs(Z)>Length) A0=2.;
                    const V Offset=Bias-Tangent*Z,Delta=Ray-Tangent*D;
                    const double NearT=FMath::Clamp(-(Offset|Delta)/FMath::Max(1.e-8,Delta.SizeSquared()),A0,FMath::Max(A0,A1));
                    if(A0<=A1&&(Offset+Delta*NearT).SizeSquared()<Patch.Radius*Patch.Radius) {++Hidden;continue;}
                    SumLift+=Lift;
                    SumAlpha+=Tint[j].A/255.;
                    TopLift=FMath::Max(TopLift,Lift);
                }
            }
        }
        if(Audit) Reads[Strip]={Samples,Lifts,Hidden,SumLift,TopLift,SumAlpha};
        // A radial slope alone leaves a triangular reflection as the
        // film wraps the timber cut or separates behind a planted leg.
        for(int y=0;y<Along;y++) for(int x=0;x<Across;x++) {
            const int j=Id+y*Across+x;
            const V Run=MeshPoints[y+1<Along?j+Across:j]-MeshPoints[y?j-Across:j];
            const V Rail=MeshPoints[x+1<Across?j+1:j]-MeshPoints[x?j-1:j];
            V Slope=(Run^Rail).GetSafeNormal(1.e-6,Direction[j]);
            if(Slope.Z<0.) Slope=-Slope;
            Direction[j]=Slope;
            FilmAxes[j]=FProcMeshTangent(V(Slope.Z,0.,-Slope.X).GetSafeNormal(1.e-10,V::ForwardVector),false);
        }
    });
    // Change only the optical boundary. The pre-step observation
    // remains the source of wetting, drainage and the next release.
    for(int Strip=0;Strip<Wet.Num();++Strip) if(auto* Piece=TimberFace[Strip]) {
        auto* Coat=Cast<Mat>(Piece->GetMaterial(0));
        if(!Coat||!S.SoakedTimber.Contains(Coat)) continue;
        const FQuat Pose=Piece->GetComponentQuat();
        const V LocalGrade=Pose.UnrotateVector(Wet[Strip].CutGrade);
        S.TimberLine(Coat,(Pose.GetAxisZ()|Wet[Strip].Span)>0.,V(LocalGrade.X,LocalGrade.Y,Wet[Strip].CutDepth));
    }
    if(Audit) for(int Strip=0;Strip<Wet.Num();++Strip) {
        const auto& [Samples,Lifts,Hidden,SumLift,TopLift,SumAlpha]=Reads[Strip];
        if(Wet[Strip].Back>Wet[Strip].Belly) {
            double Peak[3]{};
            for(int x=0;x<Across;++x) {
                const int Group=x<Across/3?0:x<2*Across/3?1:2;
                const int j=(Strip*Along+1)*Across+x;
                if(Tint[j].A) Peak[Group]=FMath::Max(Peak[Group],LiftCm[j].X);
            }
            UE_LOG(LogTemp,Display,TEXT("Water chest %d slip %.1f shoulders %.2f %.2f middle %.2f cm"),
                S.Frame-48,Wet[Strip].Speed,Peak[0],Peak[2],Peak[1]);
            continue;
        }
        if(!Samples) continue;
        const V Sight=Lens.UnrotateVector(Origin+Wet[Strip].Point-Camera);
        UE_LOG(LogTemp,Display,TEXT("Timber film %d view %.0f %.0f samples %d lifted %d hidden %d visible %.2f top %.2f alpha %.2f"),
            S.Frame-48,Sight.X,Sight.Y,Samples,Lifts,Hidden,SumLift,TopLift,SumAlpha);
    }
    if(Init) {
        Sheet->CreateMeshSection(5,MeshPoints,Index,Direction,ST,{},LiftCm,{},Tint,FilmAxes,false);
        auto* Water=CastChecked<Mat>(Sheet->GetMaterial(0));
        // Even a nearly transparent triangle can take the front-layer
        // reflection from the current below. Use the spray pass but
        // keep the attached film's water parameters and bubble path.
        auto* Spray=CastChecked<Mat>(Sheet->GetMaterial(2));
        auto* Lip=Mat::Create(Spray->Parent,Sheet);
        Lip->CopyParameterOverrides(Water);
        Lip->SetScalarParameterValue(TEXT("WaterColumn"),0.f);
        Lip->SetScalarParameterValue(TEXT("EdgeDepth"),2.1f);
        Lip->SetScalarParameterValue(TEXT("BubbleExtinction"),.62f);
        Lip->SetScalarParameterValue(TEXT("Opacity"),.46f);
        Sheet->SetMaterial(5,Lip);
    } else {
        Sheet->UpdateMeshSection(5,MeshPoints,Direction,ST,{},LiftCm,{},Tint,FilmAxes);
        if(!Sheet->IsMeshSectionVisible(5)) Sheet->SetMeshSectionVisible(5,true);
    }
    if(S.SurgeRun) UE_LOG(LogTemp,Display,TEXT("Water contact %d limbs %d ends %d ms %.4f"),
        S.Frame-48,Shins,Wet.Num()-Shins-Chests,(FPlatformTime::Seconds()-Begin)*1000.);
}

// Advection carries the donor velocity. Push exchanges drag with
// the rigid body once, after the new current has been solved.
static void TransferWater(FFlood& Flood,int From,int To,float Loss,float Gain)
{
    const V Transport=V(Flood.Qx[From],Flood.Qy[From],0.)/Flood.H[From];
    Flood.H[From]-=Loss;
    Flood.Qx[From]-=Loss*Transport.X;Flood.Qy[From]-=Loss*Transport.Y;
    AddDepth(Flood,To,Gain,From);
    Flood.Qx[To]+=Gain*Transport.X;Flood.Qy[To]+=Gain*Transport.Y;
}

// A rotating timber plunges at one end and lifts at the other.
// Transfer the change in submerged cylinder volume through its exposed edges.
// Depth gradients then drive the return flow in the regular solver.
static void Plunge(FFlood& Flood,int Cell,V Side,V Outlet,double EndShare,double Change,double Head)
{
    constexpr int N=FFlood::N;
    auto Area=[](int k){return double(FFlood::Width)*FFlood::Width*Channel.Scale[k%N]*Channel.Scale[k/N];};
    auto Across=[&](int Stride,double Component,double Outward) {
        // The two flanks receive equal shares. At a cut end, send its
        // share only to outward neighbours. Project each opening onto
        // the grid so all four demands still sum to one swept volume.
        const double Flank=.5*(1.-EndShare)*Component*Component;
        const double Axial=EndShare*Outward*Outward;
        for(int k:{Cell-Stride,Cell+Stride}) {
            const double Demand=FMath::Abs(Change)*(Flank+((k>Cell)==(Outward>0.)?Axial:0.));
            if(Demand<=0.||k<0||k>=FFlood::Cells||FMath::Abs(k%N-Cell%N)>1||Flood.H[k]<1.f||Flood.Bed[k]>=1499.f) continue;
            const double Gap=Flood.Aperture.IsEmpty()?1.:FMath::Min(Flood.Aperture[Cell],Flood.Aperture[k]);
            const int From=Change>0.?Cell:k,To=Change>0.?k:Cell;
            const double A=Area(From),B=Area(To);
            const double Rise=Flood.Bed[To]+Flood.H[To]-Flood.Bed[From]-Flood.H[From];
            const double Room=FMath::Max(.0,Head-Rise)/(1./A+1./B);
            const double Volume=FMath::Min3(Demand*Gap,.12*Flood.H[From]*A,Room);
            if(Volume>0.) TransferWater(Flood,From,To,float(Volume/A),float(Volume/B));
        }
    };
    Across(1,Side.X,Outlet.X);
    Across(N,Side.Y,Outlet.Y);
}

// A retreating disk opens the other end of the waterline. Move
// only its matched share of the existing draw through open neighbours.
// Work back from the bow so a tracer never travels more than one face.
static void ReturnAlongHull(FFlood& Flood,const FFlood::FBarrelSweep& Pass,int Behind,int Ahead,double Paid,float Dt)
{
    const int EndCell=Pass.Stern;
    if(Paid<=0.||EndCell<0||EndCell==Behind||EndCell==Ahead||Dt<=0.f) return;
    constexpr int N=FFlood::N;
    constexpr double W=FFlood::Width;
    auto Area=[](int k){return double(FFlood::Width)*FFlood::Width*Channel.Scale[k%N]*Channel.Scale[k/N];};
    auto Level=[&](int k){return double(Flood.Bed[k])+Flood.H[k];};
    double Charge=FMath::Min(Paid*Area(Behind)*Pass.Paired,
        (Pass.LeeHead-FMath::Max(0.,Level(Ahead)-Level(EndCell)))*Area(EndCell));
    if(Charge<=0.) return;
    const V Start=Flood.AtCell(Behind),Span=Flood.AtCell(EndCell)-Start;
    int Path[2*N],Count=0;
    for(int k=Behind;k!=EndCell;) {
        const int x=k%N,y=k/N;
        const V Offset=(Flood.AtCell(k)-Start).GetAbs();
        // Cross the next actual face, including on stretched cells.
        const bool AcrossX=y==EndCell/N||(x!=EndCell%N&&
            (Offset.X+.5*W*Channel.Scale[x])*FMath::Abs(Span.Y)<
            (Offset.Y+.5*W*Channel.Scale[y])*FMath::Abs(Span.X));
        const int j=k+(AcrossX?(Span.X>0.?1:-1):(Span.Y>0.?N:-N));
        const double Open=FMath::Min(Flood.Aperture[k],Flood.Aperture[j]);
        const double Depth=FMath::Min(Level(k),Level(j))-FMath::Max(Flood.Bed[k],Flood.Bed[j]);
        const double Available=Pass.LeeHead-FMath::Max(.0,Level(k)-Level(j));
        if(Open<=0.||Depth<1.||Flood.Bed[j]>=1499.f||Available<=0.) return;
        const double Travel=Dt*FMath::Sqrt(2.*Flood.Gravity*Available);
        const double Face=W*Channel.Scale[AcrossX?y:x];
        Charge=FMath::Min3(Charge,.18*Flood.H[j]*Area(j),Open*Depth*Face*Travel);
        Path[Count++]=j;
        k=j;
    }
    for(int i=0;i<Count;++i) {
        const int From=Path[i],To=i?Path[i-1]:Behind;
        TransferWater(Flood,From,To,float(Charge/Area(From)),float(Charge/Area(To)));
    }
}

void FFlood::Wake(UPrimitiveComponent* Body,float Dt)
{
    if(!Body) return;
    const int CentreCell=CellAt(Body->Bounds.Origin);
    if(CentreCell<0||!Body->IsSimulatingPhysics()) return;
    const FWaterHull Hull(Body);
    const double Radius=Hull.DisplacedRadius();
    const bool Barrel=Hull.Cap>1.&&Hull.Arm.Size2D()>Hull.Radius*.5;
    if(Barrel&&Dt>0.f&&Sprays.Num()<ImpactSprayLimit) {
        // The circular cut has no extra form drag when it spins. Its
        // material rim still carries beads across the waterline. Sweep
        // fixed points on the rotating body once for both ends.
        const V Spin=Body->GetPhysicsAngularVelocityInRadians();
        const V Axis=Hull.Arm.GetSafeNormal();
        const double TimberRadius=Hull.Cap/Axis.Size2D();
        const V Linear=Body->GetPhysicsLinearVelocityAtPoint(Hull.Centre);
        const V Span=Hull.Arm*(Hull.Ends+.5);
        auto& Film=CutFilms.FindOrAdd(Body);
        const bool Follow=Film.Interval>0.f;
        const double Slice=Follow?Film.Interval:Dt;
        const FQuat Reverse=FQuat::MakeFromRotationVector(-Spin*Slice);
        const FQuat RimFrame=Body->GetComponentQuat();
        const FQuat PriorTurn=Film.Rotation*RimFrame.Inverse();
        constexpr int Sectors=FCutFilm::Sectors;
        V Spokes[Sectors];
        for(int j=0;j<Sectors;++j) {
            const double Angle=j*(2.*UE_DOUBLE_PI/Sectors);
            Spokes[j]=RimFrame.RotateVector(V(FMath::Cos(Angle),FMath::Sin(Angle),0.)*TimberRadius);
        }
        for(int Sign:{-1,1}) {
            const V End=Span*Sign;
            Film.FaceGap[Sign>0]=CutFaceGap(*this,Hull.Centre+End);
            for(int j=0;j<Sectors;++j) {
                const V Arm=End+Spokes[j];
                const V Tip=Hull.Centre+Arm;
                const int Cell=CellAt(Tip);
                float& Depth=Film.Depth[j+(Sign>0?Sectors:0)];
                const double Last=Depth;
                Depth=-1.f;
                if(Cell<0||H[Cell]<=.7f||Bed[Cell]>=1499.f||Tip.Z<Bed[Cell]-.5||
                    (!Aperture.IsEmpty()&&Aperture[Cell]<=0.f)) continue;
                Depth=float(SurfaceZ(Tip-Origin,Cell)-Tip.Z);
                if(Depth>=0.f||(Follow&&Last<0.)) continue;
                // The old cut was under the old wave. Rewinding through
                // today's sheet can shed dry grain or miss a retreating crest.
                const V Projected=Hull.Centre-Linear*Slice+Reverse.RotateVector(Arm);
                const V From=Follow?Film.Centre+PriorTurn.RotateVector(Arm):Projected;
                // A jump by more than the cut radius beyond measured motion
                // is no continuous path for the film to follow.
                if(Follow&&V::DistSquared(From,Projected)>FMath::Square(TimberRadius)) continue;
                ShedFilm(From,Tip,TimberRadius*(UE_DOUBLE_PI/Sectors),Slice,Axis*Sign,
                    Follow?TOptional<double>(Last):TOptional<double>());
            }
        }
        // One material point per sector, spread down the wet barrel.
        // A bead remains connected until it clears the sheet. Compare
        // its normal weight to the surface tension around its neck
        // (rho*g*d^2 > 6*sigma, with d and g converted to SI).
        const uint16 LastWet=Film.WetSide;
        Film.WetSide=Film.WetBark=0;
        const double PatchRadius=FMath::Sqrt(4.*TimberRadius*Span.Size()/Sectors);
        const float Size=float(FMath::Min(2.4,.15*PatchRadius));
        const double Diameter=DropDiameter(Size);
        const double Pull=1000.*(.01*Gravity)*FMath::Square(.01*Diameter);
        for(int j=0;j<Sectors;++j) {
            const V Normal=Spokes[j]/TimberRadius;
            const bool Drips=Sprays.Num()<ImpactSprayLimit&&-Normal.Z*Pull>6.*.072;
            const V Arm=Spokes[j]+Span*((2.*j+1.)/Sectors-1.);
            const V Touch=Hull.Centre+Arm;
            const int Cell=CellAt(Touch);
            if(Cell<0||H[Cell]<=.7f||Bed[Cell]>=1499.f||Touch.Z<Bed[Cell]-.5||
                (!Aperture.IsEmpty()&&Aperture[Cell]<=0.f)) continue;
            const uint16 Bit=uint16(1u<<j);
            if(Touch.Z<=SurfaceZ(Touch-Origin,Cell)) {
                // Grain can absorb water on either side. Only a bead
                // whose normal weight overcomes adhesion can detach.
                Film.WetBark|=Bit;
                if(Drips) Film.WetSide|=Bit;
                continue;
            }
            if(!Drips||!Follow||!(LastWet&Bit)) continue;
            const V From=Film.Centre+PriorTurn.RotateVector(Arm);
            const V Projected=Hull.Centre-Linear*Slice+Reverse.RotateVector(Arm);
            if(V::DistSquared(From,Projected)>FMath::Square(TimberRadius)) continue;
            const V Bead=Touch+Normal*(.5*Diameter);
            const int Face=CellAt(Bead);
            if(Face<0||H[Face]<=.7f||Bed[Face]>=1499.f||(!Aperture.IsEmpty()&&Aperture[Face]<=0.f)) continue;
            if(Bead.Z-.5*Diameter<=SurfaceZ(Bead-Origin,Face)) {Film.WetSide|=Bit;continue;}
            Sprays.Add({Bead,Linear+(Spin^Arm),.57f,Size,false,true});
        }
        if(Follow) for(const auto& Run:Film.AtLip) {
            if(Sprays.Num()>=ImpactSprayLimit) break;
            const V Arm=Run.Point-Hull.Centre;
            const V From=Film.Centre+PriorTurn.RotateVector(Arm);
            const V Projected=Hull.Centre-Linear*Slice+Reverse.RotateVector(Arm);
            if(V::DistSquared(From,Projected)<=FMath::Square(TimberRadius)) Sprays.Add(Run);
        }
        Film.AtLip.Reset();
        Film.Centre=Hull.Centre;
        Film.Rotation=RimFrame;
        Film.Interval=0.f;
    }
    for(int k=-Hull.Ends;k<=Hull.Ends;k++) {
        const V At=Hull.Section(k);
        const int Cell=k?CellAt(At):CentreCell;
        if(Cell<0) continue;
        // Match WakeSection's dry test before reading a Chaos velocity.
        // A barrel can dip one cut before its station gets wet.
        if(!Barrel&&(H[Cell]<4.f||At.Z-Hull.Half>double(Bed[Cell]+H[Cell]))) continue;
        const V Velocity=Hull.Ends?Body->GetPhysicsLinearVelocityAtPoint(At):Body->GetPhysicsLinearVelocity();
        // A broadside log sweeps its full wet length. At end-on
        // incidence only the leading disk displaces water. Use the
        // actual section length and frame time before the generic
        // overlap correction for rounded body samples.
        TOptional<FBarrelSweep> Displacement;
        V Centre=At,Motion=Velocity;
        double Half=Hull.Half,Beam=Radius;
        if(Barrel) {
            const V Along=Hull.Arm.GetSafeNormal();
            const double R=Hull.Cap/Along.Size2D();
            const auto Flow=H[Cell]>=4.f?FWaterQuad(Cell,At-Origin).Line(*this,Cell):
                FWaterLine{V::ZeroVector,0.,0.};
            const V Relative=Flat(Velocity)-Flow.Current;
            // Flow along the barrel slips past without driving a
            // pressure wave at every station. Keep its immersion and
            // vertical entry. Only the advancing wet disk below can
            // add the end-on velocity back into the swept section.
            Motion-=Flat(Along)*(Relative|Along);
            const double Cap=Hull.Cap;
            double EndShare=0.;
            FBarrelSweep Pass{};
            // Project the submerged silhouette at both cuts. The
            // waterline can rise along a tilted barrel, or one cut
            // can be dry while the other still carries the stream.
            auto Cut=[&](V Site) {
                const int Face=CellAt(Site);
                if(Face<0||H[Face]<1.f||Bed[Face]>=1499.f) return FWaterLine{V::ZeroVector,Site.Z-Cap,Site.Z-Cap};
                return FWaterQuad(Face,Site-Origin).Line(*this,Face);
            };
            const V Back=At-Hull.Arm*.5,Front=At+Hull.Arm*.5;
            const auto A=Cut(Back),B=Cut(Front);
            // Integral of the clipped diameter along the station.
            auto Below=[&](double Start,double End) {
                if(FMath::Abs(End-Start)<1.e-5) return FMath::Clamp(.5+.25*(Start+End)/Cap,0.,1.);
                auto Integral=[&](double D) {
                    const double Part=FMath::Clamp(D+Cap,.0,2.*Cap);
                    return Part*Part/(4.*Cap)+FMath::Max(.0,D-Cap);
                };
                return (Integral(End)-Integral(Start))/(End-Start);
            };
            const double Draft=FMath::Clamp(Below(A.Level-Back.Z,B.Level-Front.Z)-Below(A.Floor-Back.Z,B.Floor-Front.Z),.0,1.);
            const double Silhouette=2.*R*Draft;
            const double Broadside=FMath::Abs(Relative|Dir(Up^Along))*Hull.Arm.Size()*Silhouette;
            double Rate=(Relative^Hull.Arm).Size()*Silhouette;
            if(FMath::Abs(k)==Hull.Ends) {
                const double Sign=k>0?1.:-1.;
                const V Tip=At+Hull.Arm*(.5*Sign);
                const int Face=CellAt(Tip);
                if(Face>=0&&H[Face]>=4.f) {
                    const auto End=FWaterQuad(Face,Tip-Origin).Line(*this,Face);
                    // The disk opens over the wet chord, the two long
                    // sides over one station each. A dry or fully
                    // submerged cut no longer intersects the surface.
                    const double Waterline=FMath::Clamp((End.Level-Tip.Z)/Cap,-1.,1.);
                    const double HalfChord=R*FMath::Sqrt(1.-Waterline*Waterline);
                    EndShare=HalfChord/(HalfChord+Hull.Arm.Size2D());
                    const V TipVelocity=Body->GetPhysicsLinearVelocityAtPoint(Tip);
                    RimEntry(Tip,TipVelocity,Dir(Along)*Sign,Cap,Dt);
                    const double Entry=FMath::Max(.0,Sign*((Flat(TipVelocity)-End.Current)|Along));
                    const double Low=End.Floor-Tip.Z;
                    const double Fraction=CylinderBelow(End.Level-Tip.Z,Cap,Cap)-CylinderBelow(Low,Cap,Cap);
                    const double Disk=UE_DOUBLE_PI*R*R*Entry*Fraction;
                    Rate+=Disk;
                    if(Disk>0.) {
                        // Apply the single displacement at its centre of
                        // flux. In an axial strike that point is the cut
                        // face, half a station beyond the barrel sample.
                        const double T=Disk/Rate;
                        Centre=FMath::Lerp(At,Tip,T);
                        Motion=FMath::Lerp(Motion,TipVelocity,T);
                        Half=FMath::Lerp(Hull.Half,Cap,T);
                        Beam=FMath::Lerp(Radius,R,T);
                        // Only the overlapping wet flux at both ends can
                        // draw a trailing trough. The rest turns locally.
                        const V Stern=Hull.Centre*2.-Tip;
                        const int TailCell=CellAt(Stern);
                        if(HalfChord>0.&&TailCell>=0&&H[TailCell]>=4.f&&Bed[TailCell]<1499.f) {
                            const auto Lee=Cut(Stern);
                            const V Leaving=Flat(Body->GetPhysicsLinearVelocityAtPoint(Stern))-Lee.Current;
                            const double Recede=Sign*(Leaving|Along);
                            if(Recede>0.&&FMath::Abs(Lee.Level-Stern.Z)<Cap) {
                                const double WetTail=CylinderBelow(Lee.Level-Stern.Z,Cap,Cap)-CylinderBelow(Lee.Floor-Stern.Z,Cap,Cap);
                                Pass.Stern=TailCell;
                                Pass.Paired=FMath::Min(Disk,UE_DOUBLE_PI*R*R*WetTail*Recede)/Rate;
                                Pass.LeeHead=FMath::Square(FMath::Min(Entry,Recede))/(2.*Gravity);
                            }
                        }
                    }
                }
            }
            // The dividing streamline is at midspan. Progressively
            // more of the side flow goes to the nearer open end.
            Pass.TotalVolume=Rate*Dt;
            Pass.SideVolume=FMath::Min(Broadside,Rate)*Dt;
            Pass.TowardEnd=Dir(Hull.Arm)*(double(k)/(Hull.Ends+.5));
            Displacement=Pass;
            if(Flow.Level>Flow.Floor&&Velocity.Z!=0.) {
                // Both cuts use the present water level. Its change
                // due to advection is already in the face flux.
                auto SubmergedFraction=[&](double Z) {
                    return CylinderBelow(Flow.Level-Z,Hull.Half,Cap)-CylinderBelow(Flow.Floor-Z,Hull.Half,Cap);
                };
                const double Delta=SubmergedFraction(At.Z)-SubmergedFraction(At.Z-Velocity.Z*Dt);
                if(Delta!=0.) Plunge(*this,Cell,Dir(Up^Along),Dir(Along)*(k>0?1.:-1.),EndShare,
                    Delta*UE_DOUBLE_PI*R*R*Hull.Arm.Size(),Velocity.Z*Velocity.Z/(2.*Gravity));
            }
        }
        WakeSection(Centre,Motion,Half,Beam,Dt/(1+Hull.Ends*.52f),Displacement);
    }
}

namespace {
// A section that was against a leg or timber last tick now belongs
// to the water. Retain its direction of separation, even if the body
// turns or leaves the pool. Bulk momentum was exchanged by WakeSection.
constexpr double WakeEnergyLoss=2.45;
// A gravity wave carries pressure down its wavelength. A broad
// shoulder travels one diameter more slowly than a narrow one.
// Keep the existing short-wave limit, and bound the history of
// unresolved, building-sized sources to two short-wave lifetimes.
double WakeClock(double Speed,double Radius)
{
    return FMath::Clamp(.5*Speed/(Radius*WakeEnergyLoss),.5,1.);
}
// For omega^2 = g k tanh(kh), the envelope moves at d(omega)/dk.
// The crest continues through it at the difference in angular speeds.
struct FWaveMotion {double Group,Slip;};
FWaveMotion WaveMotion(double Gravity,double K,double KH)
{
    const double DepthFactor=FMath::Tanh(KH);
    const double Phase=FMath::Sqrt(Gravity*DepthFactor/K);
    const double Group=.5*Phase*(1.+KH*(1.-DepthFactor*DepthFactor)/DepthFactor);
    return {Group,K*(Phase-Group)};
}
V SectionArm(V Shape,V Normal,double Radius)
{
    // On an ellipse the radius to a given normal is parallel to
    // the covariance times that normal, not the normal itself.
    const V Bearing(Shape.X*Normal.X+Shape.Y*Normal.Y,Shape.Y*Normal.X+Shape.Z*Normal.Y,0.);
    const V Ray=Bearing.GetSafeNormal(1.e-6,Normal);
    return Ray*SectionRim(Shape,Ray,Radius);
}

// The body interrupts one stream. Withhold its intercepted flow from
// the lee and divert the fraction that cannot pile up into the two
// flank currents. All volumes here are in cubic centimetres.
void DivideChest(FFlood& Flood,V At,V Axis,double Speed,double Half,double Radius,V Shape,
    double Level,double Floor,float Dt)
{
    if(Dt<=0.f||Flood.Gravity<=0.f) return;
    constexpr int N=FFlood::N;
    constexpr double W=FFlood::Width;
    const V Side=Up^Axis;
    const V Nose=SectionArm(Shape,Axis,Radius);
    const V Rail=SectionArm(Shape,Side,Radius);
    const double Beam=Rail|Side;
    // Integrate the immersed ellipse over its actual vertical range.
    // Below mid-height the measured waterline already includes the
    // narrowing of the chord. Undo this once before integration.
    const double Fraction=CylinderBelow(Level-At.Z,Half,Half)-CylinderBelow(Floor-At.Z,Half,Half);
    const double Chord=FMath::Sqrt(1.-FMath::Square(FMath::Clamp((Level-At.Z)/Half,-1.,0.)));
    if(Chord<=0.||Fraction<=0.||Beam<=0.) return;
    const double Swept=UE_DOUBLE_PI*Beam*Half*(Fraction/Chord)*Speed*Dt;
    const double Head=.5*Speed*Speed/Flood.Gravity;
    const int Centre=Flood.CellAt(At);
    const double DX=W*Channel.Scale[Centre%N],DY=W*Channel.Scale[Centre/N];
    auto Area=[](int k){return double(FFlood::Width)*FFlood::Width*Channel.Scale[k%N]*Channel.Scale[k/N];};
    auto Open=[&](int k) {
        return k>=0&&Flood.H[k]>=1.f&&Flood.Bed[k]<Level&&Flood.Aperture[k]>0.f;
    };
    auto Port=[&](V Arm,V Normal)->int {
        // Sample immediately outside the ellipse. Do not transport
        // water across a dry strip, raised bank or closed plate.
        const V Path=Arm+Normal*(.5*(DX*FMath::Abs(Normal.X)+DY*FMath::Abs(Normal.Y)));
        const int Steps=FMath::Max(1,FMath::CeilToInt(Path.Size()/(.5*W)));
        int k=Centre;
        for(int j=1;j<=Steps;++j) {
            const int Previous=k;
            k=Flood.CellAt(At+Path*(double(j)/Steps));
            if(!Open(k)||(k%N!=Previous%N&&k/N!=Previous/N&&
               !Open(k-k%N+Previous%N)&&!Open(Previous-Previous%N+k%N))) return INDEX_NONE;
        }
        return k;
    };
    if(!Open(Centre)) return;
    const int Bow=Port(Nose,Axis),Lee=Port(-Nose,-Axis);
    const int Left=Port(-Rail,-Side),Right=Port(Rail,Side);
    const int Donor=Lee>=0?Lee:Centre;
    // Reserve room for the fall of the donor as well as the rise
    // at each outlet. Never evacuate a wet cell in a single step.
    auto Draw=[&](int k) {return FMath::Min3(.18*Flood.H[k],.5*Head,Swept/Area(k));};
    auto Send=[&](int From,int To,double Volume,double Drop) {
        if(To<0||From==To||Volume<=0.) return 0.;
        const double Rise=double(Flood.Bed[To])+Flood.H[To]-Flood.Bed[From]-Flood.H[From];
        const double Room=Head-Drop-FMath::Max(.0,Rise);
        if(Room<=0.) return 0.;
        const double Parcel=FMath::Min(Volume*Flood.Aperture[To],Room*Area(To));
        TransferWater(Flood,From,To,float(Parcel/Area(From)),float(Parcel/Area(To)));
        return Parcel;
    };
    // Across the projected beam the mean squared normal component
    // is integral(1-s*s, s=0..1) = 2/3. The remainder turns sideways.
    const double Loss=Draw(Donor);
    const double Held=Send(Donor,Bow,FMath::Min(Swept*(2./3.),Loss*Area(Donor)),Loss);
    const int From=Bow==Centre?Donor:Centre;
    const double Drop=From==Donor?Loss-Held/Area(Donor):Draw(From);
    const double Share=.5*FMath::Min(Swept-Held,Drop*Area(From));
    const double A=Send(From,Left,Share,Drop);
    const double B=Send(From,Right,Share,Drop-A/Area(From));
    if(Flood.Froth.Num()==FFlood::Cells&&Level<At.Z+Half) {
        // Only the water actually turned at the exposed shoulders can
        // entrain air. Let the solver advect existing foam into the lee.
        const double Exposure=FMath::Sqrt(FMath::Max(0.,1.-FMath::Square((Level-At.Z)/Half)));
        auto Aerate=[&](int k,double Volume) {
            if(Volume<=0.) return;
            const double Height=Flood.H[k];
            const double Excess=FMath::Max(.0,1.-Flood.Gravity*Height/(Speed*Speed));
            const double Mixed=Volume/(Area(k)*Height);
            Flood.Froth[k]+=float((1.-Flood.Froth[k])*Mixed*Exposure*Excess);
        };
        Aerate(Left,A);
        Aerate(Right,B);
    }
    if(A<=0.||B<=0.||Left==Right) return;
    // Opposite impulses turn paired water. Drag against the animal
    // remains solely with the existing body/flow reaction.
    const V Turn=Side*(.5*Speed*FMath::Min(A,B));
    for(int k:{Left,Right}) {
        const V Change=Turn*((k==Left?-1.:1.)/Area(k));
        Flood.Qx[k]+=Change.X;Flood.Qy[k]+=Change.Y;
    }
}

// At a round bow the fastest transverse streams leave either side
// at 45 degrees. Find those normals on the actual waterline ellipse.
// The torso already exchanged momentum with the pool. Carry the
// unblocked tangential component past it and spend only the normal
// head left over after the water has run up the skin.
FVector2D RollShoulders(FFlood& Flood,V At,V Velocity,double Half,double Radius,V Shape,V CentreSlip)
{
    FVector2D Flanks=FVector2D::ZeroVector;
    if(Flood.Gravity<=0.f) return Flanks;
    const V Axis=Dir(CentreSlip),Side=Up^Axis;
    const V Drift=Flat(Velocity);
    auto Open=[&](int i) {
        return i>=0&&Flood.Bed[i]<450.f&&(Flood.Aperture.IsEmpty()||Flood.Aperture[i]>0.f);
    };
    for(double Sign:{-1.,1.}) {
        const V Normal=(Axis+Side*Sign).GetSafeNormal();
        const V Edge=At+SectionArm(Shape,Normal,Radius);
        const int i=Flood.CellAt(Edge);
        if(!Open(i)||Flood.H[i]<3.f) continue;
        const FWetSection Water(Flood,Edge,Half,i);
        if(Water.Wet<=0.) continue;
        const V Slip=Water.Flow-Drift;
        const double Incoming=-(Slip|Normal);
        const V Skim=Slip+Normal*Incoming;
        if(Incoming<=0.||(Skim|Axis)>=0.||(Skim|Side)*Sign<=0.) continue;
        const double Level=Flood.SurfaceZ(Edge-Flood.Origin,i);
        const double Depth=FMath::Min(Level-Flood.Bed[i],Level-At.Z+Half);
        const double Freeboard=At.Z+Half-Level;
        if(Depth<1.||Freeboard<1.) continue;
        const V Outside=Edge+Normal*Radius;
        const int k=Flood.CellAt(Outside);
        if(!Open(k)||Flood.H[k]<1.f) continue;
        const double Rise=FMath::Max(.0,Level-Flood.SurfaceZ(Outside-Flood.Origin,k));
        const double Entry=FMath::Max(.0,Water.SurfaceRate(Flood,Velocity)-Velocity.Z);
        const double Head=(Incoming*Incoming+.7*Entry*Entry)/(2.*Flood.Gravity);
        const double Climb=FMath::Min3(.76*Depth,.94*Radius,Freeboard);
        // Only the water that climbs the shoulder can fall back as
        // a travelling wake. The excess can leave as a free sheet.
        Flanks[Sign>0.]=FMath::Clamp(Head-Rise,0.,Climb);
        const double Lift=FMath::Min3(Head-Rise-Climb,.76*Depth,.42*Radius);
        if(CentreSlip.SizeSquared()<=69.*69.||Lift<=1.25) continue;
        const V Release(Edge.X,Edge.Y,Level+Climb);
        const V Launch=Skim+Up*FMath::Sqrt(2.*Flood.Gravity*Lift);
        // The film leaves above the undisturbed level. Let it fall
        // through that height before Curl returns it to the current.
        const double Life=(Launch.Z+FMath::Sqrt(2.*Flood.Gravity*(Lift+Climb)))/Flood.Gravity;
        const V Path=(Drift+Skim)*Life;
        const int Steps=FMath::Max(1,FMath::CeilToInt(Path.Size()/(.5*FFlood::Width)));
        bool Clear=true;
        for(int j=1;j<=Steps;++j) if(!Open(Flood.CellAt(Edge+Path*(double(j)/Steps)))) {Clear=false;break;}
        if(!Clear) continue;
        const int Before=Flood.Breakers.Num();
        Flood.BreakSurface(Release,Drift,Launch,float(.45*Radius));
        if(Flood.Breakers.Num()>Before) {
            auto& Lip=Flood.Breakers.Last();
            Lip.FeedDepth=float(FMath::Min(Lift,Climb));
            Lip.Life=float(Life);
        }
    }
    return Flanks;
}

bool JoinWake(TArray<FFlood::FBow>& Bows,int Keep,const FFlood::FBow& Bow,double Clock,double Dt)
{
    for(int k=Keep-1;k>=0&&(Bows[k].Age-Dt)*Clock<.086;k--) {
        auto& Prior=Bows[k];
        // A wet tip can land before its column starts to descend.
        // Preserve both front positions without sharing a phase or
        // dividing by zero while their pressure is still zero.
        if(Bow.Pressure<=0.||Prior.Pressure<=0.) continue;
        if((Prior.Axis|Bow.Axis)<.88||FMath::Abs(Prior.Radius-Bow.Radius)>.37*Bow.Radius||
            V::DistSquared2D(Prior.Point,Bow.Point)>FMath::Square(.68*Bow.Radius)) continue;
        const double Share=Bow.Pressure/(Prior.Pressure+Bow.Pressure);
        Prior.Point=FMath::Lerp(Prior.Point,Bow.Point,Share);
        // Merge amplitudes in the older wave's frame. Adding
        // only their magnitudes would erase interference.
        double Sine,Cosine;
        FMath::SinCos(&Sine,&Cosine,Bow.Phase-Prior.Phase);
        const double Real=Prior.Pressure+Bow.Pressure*Cosine;
        const double Imaginary=Bow.Pressure*Sine;
        Prior.Phase+=FMath::Atan2(Imaginary,Real);
        Prior.Pressure=FMath::Sqrt(Real*Real+Imaginary*Imaginary);
        return true;
    }
    return false;
}

void CarryWakes(FFlood& Flood,float Dt)
{
    if(Dt<=0.f) return;
    auto& Bows=Flood.Bows;
    // A pressure face releases one wave at each shoulder. Each wave
    // now has its own point and outward normal. A blocked end can die
    // while the other turns around an obstruction with the current.
    const int Count=Bows.Num();
    for(int k=0;k<Count;k++) if(Bows[k].Age==0.) {
        const auto Face=Bows[k];
        const V Mid=Face.Point-Face.Axis*(.48*Face.Radius);
        const V Out=Up^Face.Axis;
        const V Offset=Out*(.87*Face.Radius);
        Bows[k]={Mid-Offset,Face.Travel(-1.),Face.Radius,Face.Head(-1.)};
        Bows.Add({Mid+Offset,Face.Travel(1.),Face.Radius,Face.Head(1.)});
    }
    int Keep=0;
    for(auto Bow:Bows) {
        if(Bow.Pressure<=0.) continue;
        const int i=Flood.CellAt(Flood.Origin+Bow.Point);
        if(i<0||Flood.H[i]<2.f) continue;
        const double Spread=FMath::Sqrt(Flood.Gravity*Bow.Radius/PI);
        const double Clock=WakeClock(Spread,Bow.Radius);
        if((Bow.Age+Dt)*Clock>1.04||(Bow.Age*Clock>.086&&Bow.Pressure<.035)) continue;
        // A released front follows the velocity gradient across it.
        // Advect its centre continuously between cells and rotate the
        // normal as the two sides travel at different speeds.
        constexpr int N=FFlood::N;
        const auto [Base,DX,DY,U,W]=FWaterQuad(i,Bow.Point);
        // Use the same discharge and depth reconstruction as the
        // waterline. A thin return flow can otherwise carry a released
        // bow against the current that formed it. Mirror dry neighbours.
        auto Column=[&](int k) {
            if(Flood.H[k]<2.f) k=i;
            return V(Flood.Qx[k],Flood.Qy[k],Flood.H[k]);
        };
        const V SW=Column(Base),SE=Column(Base+1),NW=Column(Base+N),NE=Column(Base+N+1);
        const V South=FMath::Lerp(SW,SE,U),North=FMath::Lerp(NW,NE,U);
        const V State=FMath::Lerp(South,North,W);
        const double DepthHere=State.Z;
        const V Current=Flat(State)/DepthHere;
        // Differentiate q/h across the front. A depth change alone
        // cannot turn a wave transported by a uniform velocity.
        const V Side=Up^Bow.Axis;
        const V Gradient=FMath::Lerp(SE-SW,NE-NW,W)*(Side.X/DX)+(North-South)*(Side.Y/DY);
        const V Shear=(Flat(Gradient)-Current*Gradient.Z)/DepthHere;
        Bow.Axis=Dir(Bow.Axis-Side*((Bow.Axis|Shear)*Dt));
        // The released pair has wavelength 2R. Transport its energy
        // with the group and let the crest run through the packet.
        const double K=PI/Bow.Radius;
        const auto Wave=WaveMotion(Flood.Gravity,K,K*DepthHere);
        Bow.Point+=(Current+Bow.Axis*Wave.Group)*Dt;
        Bow.Phase+=Wave.Slip*Dt;
        const int j=Flood.CellAt(Flood.Origin+Bow.Point);
        if(j<0||Flood.H[j]<2.f) continue;
        const double Decay=FMath::Exp(-WakeEnergyLoss*Dt*Clock);
        if(Bow.Age==0.) {
            // Integrate the same incident pressure over the step
            // with the loss of this wavelength. Merge close releases
            // only while the crest remains within its first shoulder.
            Bow.Pressure*=2.3*(1.-Decay)/Clock;
            if(JoinWake(Bows,Keep,Bow,Clock,Dt)) continue;
        } else Bow.Pressure*=Decay;
        Bow.Age+=Dt;
        Bows[Keep++]=Bow;
    }
    Bows.SetNum(Keep,EAllowShrinking::No);
}

}

void FFlood::WakeSection(V At,V Velocity,double Half,double Radius,float Dt,TOptional<FBarrelSweep> Displacement,
    TOptional<V> Chest,TOptional<V> Shin,V Stroke)
{
    const int i=CellAt(At);
    if(i<0||H[i]<4) return;
    const bool Measured=Displacement.IsSet()||Chest.IsSet()||Shin.IsSet();
    const auto [Current,Floor,Level]=Measured?FWaterQuad(i,At-Origin).Line(*this,i):
        FWaterLine{V(Qx[i],Qy[i],0)/H[i],Bed[i],Bed[i]+H[i]};
    if(At.Z-Half>Level) return;
    V Relative=Flat(Velocity)-Current;
    const double Speed=Relative.Size();
    const double ImmersedDepth=FMath::Min3(2.*Half,Measured?Level-Floor:double(H[i]),Level-At.Z+Half);
    if(ImmersedDepth<1.) return;
    // The part of a live hull below the surface excludes flow even
    // while stationary. Project a rounded cross-section on the open
    // area of neighbouring cells. Exchange still uses a shared flux
    // for both sides, including the fraction transported as pigment.
    if(Aperture.IsEmpty()) Aperture.Init(1.f,Cells);
    // A round hull just touching the water presents a narrow chord.
    // Taking the full diameter here emptied the cell under a wading
    // creature. Small sections also cover only a fraction of a face.
    const double Draft=FMath::Clamp(ImmersedDepth/Half,0.,1.);
    const double Chord=FMath::Sqrt(Draft*(2.-Draft));
    const double Cover=FMath::Min(.76,ImmersedDepth/H[i])*(Chest.IsSet()?1.:Chord)*FMath::Min(1.,2.*Radius/Width);
    const double OuterReach=Chest.IsSet()?Radius*1.65:Radius;
    const int Extent=FMath::CeilToInt((OuterReach+(Chest.IsSet()?.52*Width:0.))/Width);
    // Keep the full face restriction wherever a hull can span a cell.
    // The local ray through an ellipse can be shorter than its beam.
    const double Resolved=FMath::Max(double(Width),2.*OuterReach);
    for(int y=FMath::Max(0,i/N-Extent);y<=FMath::Min(N-1,i/N+Extent);y++)
    for(int x=FMath::Max(0,i%N-Extent);x<=FMath::Min(N-1,i%N+Extent);x++) {
        const int k=y*N+x;
        V Offset=Flat(AtCell(k)-At);
        const double Reach=Chest.IsSet()?SectionRim(Chest.GetValue(),Offset.GetSafeNormal(),Radius):Radius;
        double Density=1.;
        if(Width*Channel.Scale[x]>Resolved||Width*Channel.Scale[y]>Resolved) {
            // At a wide cell the centre can miss a fully immersed shin.
            // Spread the cut over the unresolved width only, conserving
            // its integrated restriction as it passes the cell.
            const double Support=Reach+.52*Width;
            const double X=Support/(Support+.52*FMath::Max(0.,Width*Channel.Scale[x]-Resolved));
            const double Y=Support/(Support+.52*FMath::Max(0.,Width*Channel.Scale[y]-Resolved));
            Offset.X*=X;Offset.Y*=Y;
            Density=X*Y;
        }
        const double Block=1.-FMath::SmoothStep(Reach-.52*Width,Reach+.52*Width,Offset.Size());
        Aperture[k]=FMath::Min(Aperture[k],float(1.-Cover*Block*Density));
    }
    // Resolve the part visible at the waterline with the same four
    // columns and downward entry as the contact film. A log can plunge
    // at its end while drifting almost as fast as the surrounding flow.
    double Entry=0.;
    if(Radius>9.&&At.Z+Half>Level-.65*Radius) {
        const FWetSection Section(*this,At,Half,i);
        const V Slip=Flat(Velocity)-(Section.Wet>0.?Section.Flow:Current);
        const double Crossing=Velocity.Z-Section.SurfaceRate(*this,Velocity);
        Entry=FMath::Max(.0,-Crossing);
        const double MaxHead=FMath::Min(.31*ImmersedDepth,.42*Radius);
        double Lift=FMath::Min((Slip.SizeSquared()+.7*Entry*Entry)/(2.*Gravity),MaxHead);
        // A shin can withdraw at zero horizontal slip. The disappearing
        // section draws a hollow, even when the sole stays underwater.
        // Falling water alone cannot supply upward work.
        if(Shin.IsSet()&&Velocity.Z>0.&&Crossing>0.&&At.Z+Half>Level&&Dt>0.f&&Aperture[i]>0.f) {
            const double ExitRate=FMath::Min(Velocity.Z,Crossing);
            const double Head=FMath::Min(.7*ExitRate*ExitRate/(2.*Gravity),MaxHead);
            const double Span=Radius*Chord;
            if(Head>.62&&Span>6.) {
                // The wave's maximum vertical speed is omega times its
                // height. Limit the source by the exposed and swept column.
                const double K=PI/Span;
                const auto Wave=WaveMotion(Gravity,K,K*(Level-Floor));
                const double RiseRate=Head*(K*Wave.Group+Wave.Slip);
                const double Drawdown=FMath::Min3(At.Z+Half-Level,Head,FMath::Min(ExitRate,RiseRate)*Dt);
                const double Share=MaxHead/FMath::Max(MaxHead,FMath::Sqrt(Drawdown*Drawdown+Lift*Lift));
                Lift*=Share;
                // Two opposite gravity waves start in trough phase at
                // the mean release time. Their signed profiles displace
                // no net water and their horizontal impulses cancel.
                const double Age=.5*Dt/ShinCoupling;
                // Start with the same loss CarryWakes would have applied
                // while this half-step of group travel elapsed.
                const double Loss=WakeEnergyLoss*Age*WakeClock(FMath::Sqrt(Gravity/K),Span);
                const double Released=.5*Drawdown*Share*FMath::Exp(-Loss);
                // The cavity closes behind a withdrawing shin even at
                // zero horizontal slip. Carry its entrained air with the
                // water after the two wave crests separate.
                if(Froth.Num()==Cells&&Section.Wet>0.) {
                    const double Breaking=FMath::SmoothStep(.48,1.42,ExitRate/FMath::Sqrt(Gravity*Span));
                    const double Litres=.001*PI*Span*Span*Drawdown*Share*Breaking;
                    for(int j=0;j<Section.Count;++j) {
                        const int k=Section.Cell[j];
                        const double Mixed=Litres*Section.Return[j]/(Section.Wet*H[k]);
                        Froth[k]+=float((1.-Froth[k])*(1.-FMath::Exp(-Mixed)));
                    }
                }
                const V Side=(Up^Slip).GetSafeNormal(1.e-6,V::RightVector);
                const V Mouth=Flat(At-Origin)-Slip*Age;
                for(double Sign:{-1.,1.}) {
                    const V Axis=Side*Sign;
                    Bows.Add({Mouth+Axis*(Wave.Group*Age),Axis,Span,Released,Age,0.,0.,PI+Wave.Slip*Age});
                }
            }
        }
        double SplitBias=0.;
        if(Chest.IsSet()&&Slip.SizeSquared()>1.) {
            // Encode the two measured climbs in the existing pressure
            // face. FBow::Head recovers each height when it detaches.
            // Neither flank may exceed the incident centre head.
            const auto Flanks=RollShoulders(*this,At,Velocity,Half,Radius,Chest.GetValue(),Slip);
            const double Port=FMath::Square(FMath::Min(Lift,Flanks.X));
            const double Starboard=FMath::Square(FMath::Min(Lift,Flanks.Y));
            Lift=FMath::Sqrt(.5*(Port+Starboard));
            if(Lift>.62) SplitBias=(Starboard-Port)/(Starboard+Port);
        }
        if(Lift>.62&&Slip.SizeSquared()>1.) {
            const V Heading=Dir(Slip);
            if(Shin.IsSet()) SplitBias=ShinBias(Shin.GetValue(),Heading);
            const double WidthAtSurface=FMath::Max(6.,Radius*Chord);
            double Forward=0.;
            if(Shin.IsSet()&&!Stroke.IsNearlyZero()) {
                // A transverse pair makes an active forward stroke
                // indistinguishable from a planted shin. Project the
                // wave speed on the moving section. At low speed the
                // released water cannot outrun the driving stroke.
                const double SpeedAlong=Slip.Size();
                const double Wave=FMath::Sqrt(Gravity*WidthAtSurface/PI);
                const double Share=FMath::Clamp((Stroke|Heading)/SpeedAlong,0.,1.);
                Forward=Share*FMath::Min(SpeedAlong,Wave)/FMath::Max(SpeedAlong,Wave);
            }
            Bows.Add({Flat(At-Origin),Heading,WidthAtSurface,Lift,0.,SplitBias,Forward});
        }
    }
    if(Speed<WakeSpeed) return;
    V Axis=Relative/Speed;
    if(Chest.IsSet()) {
        DivideChest(*this,At,Axis,Speed,Half,Radius,Chest.GetValue(),Level,Floor,Dt);
        return;
    }
    int Ahead=CellAt(At+Axis*(Radius+Width*.52));
    int Behind=CellAt(At-Axis*(Radius+Width*.52));
    if(Ahead<0||Behind<0||Bed[Ahead]>Bed[i]+H[i]) return;
    if(H[Behind]<=1.) Behind=i;
    // The grid stretches independently in X and Y. Both pressure
    // samples can land in one column while the two shoulders have
    // open water to either side. Only the fore-aft transfer cancels.
    // The incoming flow bears against the upstream face. Redirect
    // normal momentum towards the two shoulders of the bow.
    auto Area=[](int k){return Channel.Scale[k%N]*Channel.Scale[k/N];};
    const V Across=Up^Axis;
    const double Run=FMath::Max(Width*.8,Radius+Width*.35);
    const double Submerged=FMath::Clamp((Level-At.Z+Half)/(2.*Half),0.,1.);
    // A shin or a thin plate only turns the flow intersecting its
    // wetted chord. A full face impulse made two metre-wide shoulders.
    const double CellSpan=Width*FMath::Sqrt(Area(i));
    const double WidthRatio=FMath::Min(1.,2.*Radius/CellSpan);
    // Only the waterline can draw fresh air. Chord already accounts
    // for the lower half of a grazing cut. Close the upper half as
    // the section sinks and keep transporting bubbles already present.
    const double Exposure=FMath::Sqrt(1.-FMath::Square(FMath::Clamp((Level-At.Z)/Half,0.,1.)));
    const double Aeration=Exposure*FMath::SmoothStep(.48,1.42,Speed/FMath::Sqrt(Gravity*ImmersedDepth));
    const double Head=FMath::Min(Speed,780.)*FMath::Min(1.,Speed*Dt/Width)*Submerged*Chord*WidthRatio;
    const V Mid=At+Axis*(Run*.73);
    const int Left=CellAt(Mid-Across*Run),Right=CellAt(Mid+Across*Run);
    if(Left>=0&&Right>=0&&Left!=Right&&H[Left]>=1.&&H[Right]>=1.) {
        const double VolumeScale=FMath::Min3(H[Left]*Area(Left),H[Right]*Area(Right),float(2.*Half));
        const double Turned=VolumeScale*Head*.89;
        const V Flux=Across*Turned;
        for(int k:{Left,Right}) {
            const V D=Flux*((k==Left?-1.:1.)/Area(k));
            Qx[k]+=D.X;Qy[k]+=D.Y;
            if(Froth.Num()==Cells&&Aeration>0.) {
                // Divide the turned impulse by incident speed to get
                // the water mixed into this column. Testing the impulse
                // against a speed threshold erased short time steps.
                const double Mixed=Turned/(Speed*Area(k)*H[k]);
                Froth[k]+=float((1.-Froth[k])*(1.-FMath::Exp(-Aeration*Mixed)));
            }
        }
    }
    // Resolve the waterline on the actual body before moving mass.
    // Two sheets peel away from the bow while the hull is in the flow.
    if(Speed>69&&Radius>9&&H[i]>6&&At.Z+Half>Level-.65*Radius) {
        const double Depth=Level-At.Z+Half;
        // The hull has already raised the upstream cell. Only the
        // unresolved part of its pressure belongs to the short wave.
        const double Pressure=FMath::Min3((Speed*Speed+.7*Entry*Entry)/(2.*Gravity),.31*ImmersedDepth,.42*Radius);
        // Use the free surface at the mouth of the bow. Sections
        // in a thin film still exchange momentum but cannot raise
        // an airborne sheet or a pressure ridge above that film.
        const double ContactRadius=FMath::Max(6.,Radius*Chord);
        const double Launch=FMath::Min(.83*Speed+Entry*.58,FMath::Sqrt(4.65*Gravity*Pressure));
        const V Waterline(At.X,At.Y,Level);
        // Only the extra incident energy from a driving ankle reshapes
        // the two releases. Carried, planted and submerged shins keep
        // the ambient bow. Reuse its budget and launch sites.
        double Driven=0.,Turn=0.;
        if(Shin.IsSet()&&!Stroke.IsNearlyZero()&&At.Z+Half>=Level) {
            const double Incident=Speed*Speed+.7*Entry*Entry;
            const double Passive=(Relative-Flat(Stroke)).SizeSquared()+.7*FMath::Square(FMath::Max(.0,Entry+Stroke.Z));
            Driven=FMath::Max(.0,1.-Passive/Incident);
            Turn=ShinBias(Shin.GetValue(),Axis);
        }
        const int FirstSide=Driven*Turn>0.?1:-1;
        const double ScaleJet=Launch*FMath::Clamp(Depth/FMath::Max(14.,Half),.26,1.);
        const double JetA=ScaleJet*(.92+.19*FMath::Cos(Seconds*21.+FirstSide*1.14));
        const double JetB=ScaleJet*(.92+.19*FMath::Cos(Seconds*21.-FirstSide*1.14));
        const double MeanJet=.5*((JetA>93.?JetA*JetA:0.)+(JetB>93.?JetB*JetB:0.));
        for(int Sign:{FirstSide,-FirstSide}) {
            const double Deflect=(1.-Driven)*FMath::Sin(Seconds*11.3+Sign*2.7+At.Y*.071);
            const V Normal=Dir(Axis*(.56+.21*Deflect)+(Up^Axis)*(.79*Sign));
            const double Rim=Driven>0.?FMath::Lerp(ContactRadius,SectionRim(Shin.GetValue(),Normal,ContactRadius),Driven):ContactRadius;
            V Edge=Waterline+Normal*Rim;
            const int EdgeCell=CellAt(Edge);
            if(EdgeCell<0||H[EdgeCell]<1.) continue;
            Edge.Z=SurfaceZ(Edge-Origin,EdgeCell);
            const V Push=Current+Relative*.27;
            double Power=Sign==FirstSide?JetA:JetB;
            if(Driven>0.) Power=FMath::Sqrt(FMath::Lerp(Power>93.?Power*Power:0.,MeanJet*(1.+Sign*Turn),Driven));
            if(Power>93.) BreakSurface(Edge,Push.GetClampedToMaxSize(910.),Normal*Power*.72+Up*Power,ContactRadius*(.68+.21*Deflect));
        }
    }
    double Size=FMath::Min(1.,Radius/Width);
    // Move only the submerged cross-section through this face.
    // The lee supplies exactly what the upstream side receives. A
    // lifted column stops accepting more once the head difference
    // reaches the incident kinetic head. Reserve the shoulder share.
    constexpr double Split=.24;
    const double Unresolved=1.-FMath::SmoothStep(.5,1.,Radius/Width);
    const double Swept=Displacement.IsSet()?Displacement->TotalVolume/(Width*Width):
        2.*Radius*Chord*ImmersedDepth*Speed*Dt/(Width*Width);
    const double DonorDepth=FMath::Min(double(H[Behind]),ImmersedDepth);
    float Height=0.f;
    if(Behind!=Ahead) {
        Height=DonorDepth*FMath::Min(.18,Size*Chord*Speed*Dt/Width*.43);
        if(Displacement.IsSet()) {
            const double Limit=Speed*Speed/(2.*Gravity);
            const double Rise=FMath::Max(.0,double(Bed[Ahead]+H[Ahead]-Bed[Behind]-H[Behind]));
            const double Room=FMath::Max(.0,Limit-Rise)/(1.+Area(Behind)/Area(Ahead));
            Height=FMath::Min3(.18*DonorDepth,Room,Swept*(1.-Split*Unresolved)/Area(Behind));
        }
        TransferWater(*this,Behind,Ahead,Height,Height*Area(Behind)/Area(Ahead));
    }
    if(Froth.Num()==Cells&&(Behind!=Ahead||(Shin.IsSet()&&Aperture[i]>0.f))) {
        const float Entrain=Exposure*Chord*FMath::SmoothStep(56.,577.,Speed)*WidthRatio;
        // A shin can sweep the waterline even when both pressure sites
        // share a cell. Seed only its lee there. Using the cell span for
        // both travel and width bounds coverage by the swept area.
        const double TravelWidth=Behind==Ahead?CellSpan:Width;
        const float Travel=float(1.-FMath::Exp(-Speed*Dt/TravelWidth));
        if(Behind!=Ahead) Froth[Ahead]+=Travel*FMath::Max(0.f,Entrain*.23f-Froth[Ahead]);
        Froth[Behind]+=Travel*FMath::Max(0.f,Entrain*.62f-Froth[Behind]);
    }
    // A shin or a timber narrower than the grid can sit entirely
    // inside one cell. Split a fraction of its swept water into two
    // side currents. The solver carries them away and closes the wake.
    // Use face neighbours only, with continuous weights as a log turns.
    if(Unresolved<=0.) {
        if(Displacement.IsSet()) ReturnAlongHull(*this,Displacement.GetValue(),Behind,Ahead,Height,Dt);
        return;
    }
    // Once the pressure face has reached the incident head, the
    // residual broadside discharge has to turn around the end of the
    // timber. Do not send that same parcel through the front as well.
    double Routed=Split*Swept,Bias=Shin.IsSet()?ShinBias(Shin.GetValue(),Axis):0.;
    if(Displacement.IsSet()&&Displacement->TotalVolume>0.) {
        const double Share=Displacement->SideVolume/Displacement->TotalVolume;
        const double Unspent=FMath::Max(.0,Swept*(1.-Split*Unresolved)-Height*Area(Behind));
        // The resolved bow already turns a paired jet about its
        // centre. Only the excess blocked by the pressure limit
        // leaves down the length of the hull toward the nearer end.
        const double Overflow=Share*Unspent;
        Routed+=Overflow;
        Bias=(Displacement->TowardEnd|Across)*(Overflow/Routed);
    }
    const double Packet=Unresolved*FMath::Min(.05*H[i]*Area(i),Routed);
    const V Drift=V(Qx[i],Qy[i],0.)/H[i];
    const double Surface=Bed[i]+H[i];
    const double Dynamic=Speed*Speed/(2.*Gravity);
    auto Opening=[&](int k) {
        if(H[k]<1.f||Bed[k]>=Surface) return 0.;
        return Aperture[k]*FMath::Clamp((Surface+Dynamic-Bed[k]-H[k])/Dynamic,0.,1.);
    };
    double Diverted=0.;
    auto Divide=[&](int Stride,double Component) {
        const int A=i-Stride,B=i+Stride;
        if(A<0||B>=Cells||(Stride==1&&(i%N==0||i%N==N-1))) return;
        const double Share=.5*Component*Component*Packet;
        const double Skew=Bias*FMath::Sign(Component);
        const double First=Share*(1.-Skew)*Opening(A),Last=Share*(1.+Skew)*Opening(B);
        if(First+Last<=0.) return;
        Diverted+=First+Last;
        const double Take=(First+Last)/Area(i);
        H[i]-=Take;
        Qx[i]-=Take*Drift.X;Qy[i]-=Take*Drift.Y;
        const V Turn=Across*FMath::CopySign(.57*FMath::Min(Speed,780.),Component);
        // One side can drain when the other is pinned against a wall.
        // Only the paired fraction gets equal and opposite impulses.
        const double Paired=FMath::Min(First,Last);
        for(int k:{A,B}) {
            const double Amount=k==A?First:Last;
            if(Amount<=0.) continue;
            const double Gain=Amount/Area(k);
            const V Stream=Drift+Turn*((k==A?-Paired:Paired)/Amount);
            AddDepth(*this,k,Gain,i,Aeration);
            Qx[k]+=Gain*Stream.X;Qy[k]+=Gain*Stream.Y;
        }
    };
    Divide(1,Across.X);
    Divide(N,Across.Y);
    // An advancing disk and the upstream sample can share a cell.
    // In that case the lateral split just debited the very crest
    // whose share had already excluded this water. Supply the actual
    // diverted volume from the lee within the same head and draw limits.
    if(Displacement.IsSet()&&Behind!=Ahead&&i==Ahead&&Diverted>0.) {
        const double Ratio=Area(Behind)/Area(Ahead);
        const double Rise=double(Bed[Ahead])+H[Ahead]-Bed[Behind]-H[Behind];
        const double Room=(Dynamic-FMath::Max(.0,Rise))/(1.+Ratio);
        const double Loss=FMath::Min3(.18*DonorDepth-Height,Room,Diverted/Area(Behind));
        if(Loss>0.) {
            TransferWater(*this,Behind,Ahead,float(Loss),float(Loss*Ratio));
            Height+=float(Loss);
        }
    }
    if(Displacement.IsSet()) ReturnAlongHull(*this,Displacement.GetValue(),Behind,Ahead,Height,Dt);
}

// Cut spray is still tentative until Whitewater first advances it.
// An impact packet must fit whole. Find enough unshown beads before
// removing any, preserving the order of every other release.
bool FFlood::ReserveImpact(int Count)
{
    int Need=Sprays.Num()+Count-ImpactSprayLimit;
    if(Need<=0) return true;
    int First=Sprays.Num();
    while(First>0&&Need>0) if(Sprays[--First].PendingFilm) --Need;
    if(Need>0) return false;
    int Kept=First;
    for(int k=First+1;k<Sprays.Num();++k) if(!Sprays[k].PendingFilm)
        Sprays[Kept++]=Sprays[k];
    Sprays.SetNum(Kept,EAllowShrinking::No);
    return true;
}

// Only a crossing can release film. A moving timber can be uncovered
// by a falling trough even while the cut itself is descending.
void FFlood::ShedFilm(V From,V To,double Radius,double Dt,V CutNormal,TOptional<double> PriorDepth)
{
    if(Dt<=0.||Radius<=0.||Sprays.Num()>=ImpactSprayLimit) return;
    auto OpenCell=[&](V At) {
        const int i=CellAt(At);
        return i>=0&&H[i]>.7f&&Bed[i]<1499.f&&
            (Aperture.IsEmpty()||Aperture[i]>0.f)?i:INDEX_NONE;
    };
    const int Old=OpenCell(From),Now=OpenCell(To);
    if(Old<0||Now<0||From.Z<Bed[Old]-.5) return;
    const double Depth=PriorDepth.IsSet()?PriorDepth.GetValue():SurfaceZ(From-Origin,Old)-From.Z;
    const double Lift=To.Z-SurfaceZ(To-Origin,Now);
    if(Depth<0.||Lift<=0.) return;
    const V Speed=(To-From)/Dt;
    const double Opening=(Depth+Lift)/Dt;
    const double Head=FMath::Square(FMath::Clamp(Speed.Z,0.,Opening))/(2.*Gravity);
    const bool Drain=Head<.35;
    if(Drain&&(!PriorDepth.IsSet()||CutNormal.IsZero()||Speed.IsNearlyZero())) return;
    const double Age=Dt*Lift/(Depth+Lift);
    // A crossing carries the ambient drift in full. Only the motion
    // relative to the water can slip. Don't let an advancing cut
    // overtake its own beads, or tow them on the receding side.
    const V Crossing=To-Speed*Age;
    const int Face=OpenCell(Crossing);
    if(Face<0) return;
    const V Relative=Speed-FWaterQuad(Face,Crossing-Origin).Line(*this,Face).Current;
    // Apply the same separation threshold to drainage. Slip can
    // detach a bead but cannot launch it against gravity.
    if(Drain&&FMath::Min(Relative.SizeSquared(),Opening*Opening)/(2.*Gravity)<.35) return;
    const V Slip=Relative-CutNormal*FMath::Max(.0,Relative|CutNormal);
    const V Across=(Up^Relative).GetSafeNormal(1.e-6,V::RightVector);
    const V Rear=Up^Across;
    const int Count=FMath::Clamp(FMath::CeilToInt(FMath::Sqrt(Head)),1,5);
    for(int k=0;k<Count&&Sprays.Num()<ImpactSprayLimit;++k) {
        const double U=(2.*k+1.-Count)/Count;
        const double Carry=.69+.21*FMath::Sin(3.*k+Seconds*11.);
        // Let the beads clear the disk. Tangential spread stays on
        // the exposed side of the wood throughout the release.
        const V Offset=CutNormal.IsZero()?(Across*U+Rear*(1.-U*U))*(.81*Radius):
            (CutNormal*(.39+.22*Carry)+(Up^CutNormal)*(.81*U))*Radius;
        const V Release=Drain?Speed:Speed-Slip*(1.-Carry);
        const V At=Crossing+Offset+Release*Age-Up*(.5*Gravity*Age*Age);
        const int i=OpenCell(At);
        if(i<0||At.Z<=SurfaceZ(At-Origin,i)) continue;
        const float Size=float(FMath::Min(2.4,.15*Radius)*Carry);
        // Timber emits inside this update. Feet emit after physics
        // and already belong to the preceding pose on the next step.
        Sprays.Add({At,Release-Up*(Gravity*Age),.57f,Size,false,!CutNormal.IsZero()});
    }
}

// When a pad or the cut end of a log enters the water, the submerged
// chord grows rapidly. Release one lip as the lower half of the radius
// crosses the waterline. The rising edge, spray and reflected wave then
// belong to the current. WakeSection already moved the bulk water.
void FFlood::RimEntry(V At,V Velocity,V Outlet,double Radius,double Dt)
{
    if(Dt<=0.||Radius<=0.) return;
    const int Cell=CellAt(At);
    if(Cell<0||H[Cell]<2.f||Bed[Cell]>=1499.f) return;
    const auto Line=FWaterQuad(Cell,At-Origin).Line(*this,Cell);
    const double Depth=Line.Level-Line.Floor;
    if(Depth<2.) return;
    // Measure the crossing in the same moving waterline as the
    // pressure film. A wave can hit a level log. Riding the crest
    // at its own vertical speed displaces no additional water.
    // Sample at the surface so the last rising edge still sees the flow.
    const FWetSection Water(*this,V(At.X,At.Y,Line.Level),Radius,Cell,Radius);
    const double Crossing=Velocity.Z-Water.SurfaceRate(*this,Velocity);
    const bool Leaving=Crossing>0.;
    const double Passed=Leaving?At.Z-Radius-Line.Level:Line.Level-At.Z+.5*Radius;
    if(Passed<0.||Passed>=FMath::Abs(Crossing)*Dt) return;
    const double Age=Passed/FMath::Abs(Crossing);
    const V Slip=Flat(Velocity)-Line.Current;
    // The displaced sheet draws its energy from entry and from the
    // incident stream on the leading face. A retreating end cannot
    // use the stream behind it to launch a second jet.
    // Receding water alone cannot fling a sheet upward. Release
    // only the head carried up by a cut that clears the surface.
    const double Lift=FMath::Clamp(Velocity.Z,.0,FMath::Max(.0,Crossing));
    const double Energy=Leaving?.36*FMath::Square(Lift):
        FMath::Square(Crossing)+.25*FMath::Square(FMath::Max(.0,Slip|Outlet));
    const double Head=Energy/(2.*Gravity);
    const double Rise=FMath::Min3(Head,.64*Radius,.48*Depth);
    if(Rise<1.6) return;
    // Preserve tangential entrainment at the cut. Only incoming
    // flow has to match the normal speed of a solid waterline.
    V Drift=Line.Current+Slip*.19;
    if(!Leaving) Drift+=Outlet*FMath::Max(0.,(Velocity-Drift)|Outlet);
    const V Entry=Flat(At-Origin-Velocity*Age)+(Leaving?V::ZeroVector:Outlet*(.43*Radius))+Drift*Age;
    LiftRim(*this,Entry,Drift,Age,Radius,Rise,Depth,Leaving?V::ZeroVector:Outlet,Line.Current);
}

// A foot entering a wet cell displaces its own submerged volume. Send
// that water to the open edges, adding a directional component for the
// push-off. Wake handles the much larger displacement of the torso.
void FFlood::Footprint(V At,V Speed,float Radius)
{
    const int i=CellAt(At);
    if(i<0||H[i]<.7f||At.Z>Bed[i]+H[i]+4.) return;
    if(At.Z+Radius*6.<Bed[i]+H[i]) return;
    // A heel carried with the water adds no lateral work. A vertical
    // landing still displaces a ring, with no preferred fan direction.
    const V Current=V(Qx[i],Qy[i],0)/H[i];
    const V Travel=Flat(Speed)-Current;
    const bool Skids=Travel.SizeSquared()>=50.*50.;
    if(!Skids&&Speed.Z>-50.) return;
    int Edges[4],Count=0;
    for(int j:{i-1,i+1,i-N,i+N}) {
        if(j>=0&&j<Cells&&FMath::Abs(i%N-j%N)<=1&&Bed[j]<Bed[i]+H[i]+2.) Edges[Count++]=j;
    }
    if(!Count) return;
    const double Depth=FMath::Min(double(H[i]),Radius*1.6);
    // A deeply submerged tread still pushes the current. Only the
    // fraction reaching the surface can lift an aerated ring. The
    // submerged section already exchanges momentum in WakeSection.
    const double Buried=FMath::Max(.0,(Bed[i]+H[i]-At.Z)/FMath::Max(1.f,Radius)-.31);
    const double Release=FMath::Exp(-.81*Buried);
    const double Amount=Release*FMath::Min(PI*Radius*Radius*Depth,H[i]*WaterCellArea(i)*.45);
    const V Heel=Travel.GetClampedToMaxSize(756.);
    const double Slap=FMath::Clamp(Heel.Size()*.46-Speed.Z*.34,71.,387.);
    const double Surface=H[i]+Bed[i];
    const double Lower=Amount/WaterCellArea(i);
    H[i]-=Lower;Qx[i]-=Lower*Current.X;Qy[i]-=Lower*Current.Y;
    if(Froth.IsEmpty()) Froth.Init(0,Cells);
    Froth[i]=FMath::Max(Froth[i],float(Release*(.29+Slap*.0011)));
    for(int k=0;k<Count;k++) {
        const int j=Edges[k];
        const double Rise=Amount/(Count*WaterCellArea(j));
        const V Direction=Dir(AtCell(j)-AtCell(i));
        const V Flow=Current+Direction*Slap+Heel*.18;
        AddDepth(*this,j,Rise,i);Qx[j]+=Rise*Flow.X;Qy[j]+=Rise*Flow.Y;
    }
    const V Top(At.X,At.Y,Surface);
    if(Skids) for(int Sign:{1,-1}) {
        const V Ahead=Dir(Heel);
        const V Fan=(Up^Ahead)*Sign-Ahead*.29;
        BreakSurface(Top+Fan*Radius*.72,Current+Heel*.12,
            (Fan*.54+Up*.75)*Slap*Release*FMath::Min(1.,.51+Depth/38.),Radius*.88);
    }
    if(Rings.Num()<40) {
        Rings.Add({Flat(At-Origin),Current,0.f,Radius,
            float(Release*FMath::Min(14.,Depth*.62+Slap*.017)),float(FMath::Sqrt(double(Gravity)*FMath::Max(4.,Depth)))});
    }
    Runoff=1.;
}

// The depth grid carries mass between cells. Within nine metres of
// the riser, resolve the distribution across each cell. The sum of
// the subcells is corrected against their parent after every step.
namespace {
constexpr int Divisions=12,DetailRadius=9,SideCells=2*DetailRadius+1;
constexpr int DetailEdge=SideCells*Divisions;
constexpr float PitchCm=FFlood::Width/Divisions;
// Water depth in cm at which a sheet sample first contributes light.
constexpr float VisibleWaterDepth=.04f;
constexpr double SlopeLimit=.44,DraftLimit=.39;
double WakeWidth(double Radius) { return .47*Radius+PitchCm; }
constexpr double MidPoint=(DetailEdge-1)*.5;
float DetailSample(const TArray<float>& Values,double X,double Y)
{
    X=FMath::Clamp(X,0.,double(DetailEdge-1));
    Y=FMath::Clamp(Y,0.,double(DetailEdge-1));
    const int x=FMath::Min(int(X),DetailEdge-2),y=FMath::Min(int(Y),DetailEdge-2);
    const int i=y*DetailEdge+x;
    const float a=X-x,b=Y-y;
    return FMath::Lerp(FMath::Lerp(Values[i],Values[i+1],a),
        FMath::Lerp(Values[i+DetailEdge],Values[i+DetailEdge+1],a),b);
}
}

// Displace an equal amount of water into the lip around the
// impact. Distribute the falling momentum across the nearest wet
// samples without adding another parcel to the hydrant supply.
void FFlood::Reentry(V Point,float Crest)
{
    const double X=Point.X/PitchCm+MidPoint,Y=Point.Y/PitchCm+MidPoint;
    if(X<3.||Y<3.||X>=DetailEdge-3||Y>=DetailEdge-3||Crest<=0.f) return;
    if(Heave.IsEmpty()) {
        Heave.Init(0.f,DetailEdge*DetailEdge);
        HeaveRate.Init(0.f,Heave.Num());
    }
    const int x0=int(X),y0=int(Y);
    auto Wet=[&](int i) {
        const int Parent=Source-DetailRadius*(N+1)+(i%DetailEdge)/Divisions+N*((i/DetailEdge)/Divisions);
        return H[Parent]>.12f;
    };
    for(int y=y0;y<=y0+1;y++) for(int x=x0;x<=x0+1;x++) {
        const int i=y*DetailEdge+x;
        if(!Wet(i)) continue;
        const double Weight=(1.-FMath::Abs(x-X))*(1.-FMath::Abs(y-Y));
        const float Speed=Crest*Weight*FMath::Sqrt(Gravity/PitchCm);
        // Equal and opposite pairs keep the centre of a vertical
        // impact still. A dry curb blocks the arc on its side.
        for(int Offset:{1,DetailEdge,DetailEdge+1,DetailEdge-1}) {
            if(!Wet(i+Offset)||!Wet(i-Offset)) continue;
            const float Ejected=Speed*(Offset==1||Offset==DetailEdge?.82f:.49f);
            HeaveRate[i]-=2.f*Ejected;
            HeaveRate[i-Offset]+=Ejected;
            HeaveRate[i+Offset]+=Ejected;
        }
    }
    RippleLife=3.f;
}

// Linear gravity waves on the same subcells as transported dye.
// The two neighbours of each wet edge receive opposite accelerations.
// Bound the phase velocity at the longest resolved splash wavelength.
void FFlood::StepRipples(float Dt)
{
    if(Heave.IsEmpty()||Dt<=0.f) return;
    RippleLife-=Dt;
    if(RippleLife<=0.f) {
        Heave.Reset();
        HeaveRate.Reset();
        return;
    }
    // Reentry creates the two detail grids together. Their storage
    // stays fixed until all strips finish, including the seam reads.
    constexpr int Samples=DetailEdge*DetailEdge;
    check(Heave.Num()==Samples&&HeaveRate.Num()==Samples&&H.Num()==Cells);
    float* RESTRICT Heights=Heave.GetData();
    float* RESTRICT Rates=HeaveRate.GetData();
    const float* Depths=H.GetData();
    static constexpr float Deep=3.f*PitchCm;
    const int Count=FMath::Max(1,FMath::CeilToInt(Dt*FMath::Sqrt(Deep*Gravity)/(.53f*PitchCm)));
    const float StepTime=Dt/Count;
    const float Wave=Gravity*StepTime/(PitchCm*PitchCm);
    const float Drag=FMath::Exp(-2.87f*StepTime);
    for(int Pass=0;Pass<Count;++Pass) {
        // Each worker owns a strip one solver cell high. At a shared
        // edge both strips read the same heights but update only their
        // own rates. Keep the final upward impulse after the last row's
        // horizontal links, in the same summation order as the interior.
        ParallelFor(TEXT("WaterRipples"),SideCells,2,[Heights,Rates,Depths,Wave](int Strip) {
            const int Row=Source-DetailRadius*(N+1)+Strip*N;
            const int First=Strip*Divisions;
            for(int y=First;y<First+Divisions;y++) {
                for(int j=0;j<SideCells;j++) {
                    const int Cell=Row+j,Start=y*DetailEdge+j*Divisions;
                    const float Depth=FMath::Min(Deep,Depths[Cell]);
                    if(Depth<=.12f) {
                        for(int i=Start;i<Start+Divisions;++i) Heights[i]=Rates[i]=0.f;
                        continue;
                    }
                    auto Couple=[&](int i,int Other,float Joint) {
                        if(Joint<=.12f) return;
                        const float Speed=Wave*Joint*(Heights[i]-Heights[Other]);
                        Rates[i]-=Speed;
                        Rates[Other]+=Speed;
                    };
                    for(int i=Start+1;i<Start+Divisions;i++) Couple(i,i-1,Depth);
                    if(j) Couple(Start,Start-1,FMath::Min(Depth,Depths[Cell-1]));
                    if(y>First) for(int i=Start;i<Start+Divisions;++i) Couple(i,i-DetailEdge,Depth);
                    else if(y>0) {
                        const float Joint=FMath::Min(Depth,Depths[Cell-N]);
                        if(Joint>.12f) for(int i=Start;i<Start+Divisions;++i) {
                            const float Speed=Wave*Joint*(Heights[i]-Heights[i-DetailEdge]);
                            Rates[i]-=Speed;
                        }
                    }
                }
            }
            if(Strip+1==SideCells) return;
            for(int j=0;j<SideCells;j++) {
                const int Cell=Row+j,Start=(First+Divisions-1)*DetailEdge+j*Divisions;
                const float Joint=FMath::Min3(Deep,Depths[Cell],Depths[Cell+N]);
                if(Joint>.12f) for(int i=Start;i<Start+Divisions;++i) {
                    const float Speed=Wave*Joint*(Heights[i+DetailEdge]-Heights[i]);
                    Rates[i]+=Speed;
                }
            }
        });
        for(int i=0;i<Samples;++i) {
            Rates[i]*=Drag;
            Heights[i]+=Rates[i]*StepTime;
        }
    }
}

// A falling strip presses into the receiving column. Its two sides
// leave together, so the vertical impact cannot add a horizontal kick.
struct FCrestEntry {
    V Run,At,Entry;
    FWaterLine Water;
    double Close,Age,Down;
    int Seat;
    bool Bank;
};

static double EntrySpeed(const FFlood::FBreaker& Lip,double G,double At)
{
    const double Fall=G*At-Lip.Throw.Z;
    if(At<Lip.MetAt) return FMath::Max(.0,Fall);
    const double Down=FMath::Max(.0,Fall-Lip.MeanKickZ);
    // When the tip brakes harder, it lands later. The mean column
    // can spend only the height the tip actually fell. Keep the lower
    // time-limited speed for a rising partner that was turned earlier.
    if(Lip.KickZ<=Lip.MeanKickZ) return Down;
    const double ExtraDrop=(At-Lip.MetAt)*(Lip.KickZ-Lip.MeanKickZ);
    return FMath::Sqrt(FMath::Max(.0,Down*Down-2.*G*ExtraDrop));
}

static TOptional<FCrestEntry> CrestEntry(const FFlood& Pool,const FFlood::FBreaker& Lip,V Tip,int Cell,float Dt)
{
    if(Dt<=0.f||Pool.Gravity<=0.f||Pool.Qx.IsEmpty()||Lip.HalfWidth<=0.f) return {};
    const V Run=Flat(Lip.Flow+Lip.Throw);
    const double Fall=Pool.Gravity*double(Lip.Age)-Lip.Throw.Z-Lip.KickZ;
    if(Fall<=0.||Run.IsNearlyZero()) return {};
    // Intersect the ballistic arc with the strip of surface between
    // the two samples. A submerged or retired face is no fresh impact.
    const double StepTime=FMath::Min(Dt,float(Lip.Age-Lip.MetAt));
    if(StepTime<=0.) return {};
    const double High=Lip.StartGap;
    // The pending return was sampled before the first visible gas
    // layer. That layer cannot advance the same pressure impulse.
    const double Deep=Lip.PendingDepth>=0.f?Lip.PendingDepth:Pool.SurfaceZ(Tip-Pool.Origin,Cell)-Tip.Z;
    if(High<0.||Deep<=0.) return {};
    const double Close=(High+Deep)/StepTime+.5*Pool.Gravity*StepTime;
    const double Age=2.*Deep/(Close+FMath::Sqrt(FMath::Max(.0,Close*Close-2.*Pool.Gravity*Deep)));
    const double Down=Fall-Pool.Gravity*Age;
    if(Down<=0.) return {};
    const V At=Flat(Tip-Pool.Origin)-Run*Age;
    const int Receiver=Pool.CellAt(Pool.Origin+At);
    if(Receiver<0||Pool.H[Receiver]<2.f||Pool.Bed[Receiver]>=450.f||(!Pool.Aperture.IsEmpty()&&Pool.Aperture[Receiver]<=0.f)) return {};
    const auto Water=FWaterQuad(Receiver,At).Line(Pool,Receiver);
    // The film rides the midpoint of the two waves for the submerged
    // fraction of the interval. Keep it at impact if the bank intervenes.
    const V Entry=At+Water.Current*Age;
    const int Carried=Pool.CellAt(Pool.Origin+Entry);
    const bool Bank=Carried<0||Pool.H[Carried]<=1.f||Pool.Bed[Carried]>=450.f||
        (!Pool.Aperture.IsEmpty()&&Pool.Aperture[Carried]<=0.f);
    // The centre determines the crossing. The whole column pays the wave.
    const double ColumnSpeed=EntrySpeed(Lip,Pool.Gravity,Lip.Age-Age);
    // Resolve the impact in the receiving column's frame. A tip
    // running up a slope can close faster without lifting the pool.
    // Accept extra rise only when both the current and crossing show it.
    const double Rise=Pool.PeelRise(Pool.Origin+At+Up*Water.Level,Water.Level-Water.Floor);
    const double Rising=FMath::Max(.0,Close-Pool.Gravity*Age-Down);
    const double Relative=FMath::Max(.0,ColumnSpeed+FMath::Min(Rise,Rising));
    return FCrestEntry{Run,At,Entry,Water,Close,Age,Relative,Bank?Receiver:Carried,Bank};
}

struct FCrestPress {
    double Depth,Column,Radius,Speed,Sigma,Rate,Lift;
    FWaveMotion Wave;
};

static FCrestPress EntryPress(const FFlood::FBreaker& Lip,const FCrestEntry& Hit,double Gravity)
{
    const auto& Water=Hit.Water;
    const double Down=Hit.Down;
    const double Depth=Water.Level-Water.Floor;
    // Integrate the linear supply from the centre to each rim. Use
    // an equal-area footprint and share normal momentum with the pool.
    const double Column=Lip.Column();
    const double Radius=FMath::Sqrt(2.*Lip.HalfWidth*Column/PI);
    const double K=PI/Radius,Speed=FMath::Sqrt(Gravity/K);
    const auto Wave=WaveMotion(Gravity,K,K*Depth);
    const double Sigma=WakeWidth(Radius);
    // Opposite odd profiles cancel in height on entry. Their centre
    // speeds add, from both phase change and translation of the packet.
    const double Rate=Wave.Slip+FMath::Sqrt(3.)*Wave.Group/Sigma;
    const double Lift=FMath::Min3(Down*Column/((Depth+Column)*Rate),SlopeLimit*Sigma/FMath::Sqrt(6.),DraftLimit*Depth);
    return {Depth,Column,Radius,Speed,Sigma,Rate,Lift,Wave};
}

static void EntryWaves(TArray<FFlood::FBow>& Bows,const FCrestEntry& Hit,const FCrestPress& Press,float Dt)
{
    const auto& [Run,At,Entry,Water,Close,Age,Down,Carried,Bank]=Hit;
    const auto& [Depth,Column,Radius,Speed,Sigma,Rate,Lift,Wave]=Press;
    const double Clock=WakeClock(Speed,Radius);
    const double Load=.5*Lift*(Sigma/Radius)*FMath::Exp(-WakeEnergyLoss*Age*Clock);
    for(double Sign:{-1.,1.}) {
        const V Axis=Dir(Run)*Sign;
        const FFlood::FBow Wavefront{At+(Water.Current+Axis*Wave.Group)*Age,Axis,Radius,Load,Age,0.,0.,PI*.5+Wave.Slip*Age};
        if(!JoinWake(Bows,Bows.Num(),Wavefront,Clock,Dt)) Bows.Add(Wavefront);
    }
}

int FFlood::CrestWash(FBreaker& Lip,V Tip,int Cell,float Dt)
{
    const auto Hit=CrestEntry(*this,Lip,Tip,Cell,Dt);
    if(!Hit.IsSet()) return INDEX_NONE;
    const auto& [Run,At,Entry,Water,Close,Age,Down,Carried,Bank]=*Hit;
    const auto Press=EntryPress(Lip,*Hit,Gravity);
    const auto& [Depth,Column,Radius,Speed,Sigma,Rate,Lift,Wave]=Press;
    if(!Bank) {
        Lip.FirstWet=float(Age);
        Lip.PrintAt=FVector2f(float(Entry.X),float(Entry.Y));
        Lip.PrintAir=FMath::Max(0.f,Lip.ReturnedAir(Carried)-Froth[Carried]);
        Lip.PrintSpeed=float(Rate*Lift);
    }
    EntryWaves(Bows,*Hit,Press,Dt);
    if(Bank) return Carried;
    // Invert the impulse balance above. Only a limited wave can leave
    // normal momentum in the strip. A receding surface further limits
    // closure. Use the same entry rim, wet depth and admission as a shin.
    const double Paid=(Depth+Column)*Rate*Lift;
    const double Excess=FMath::Min(Down,Close-Gravity*Age)*Column-Paid;
    if(Excess>0.&&Column>0.) {
        const double Rise=FMath::Min3(FMath::Square(Excess/Column)/(2.*Gravity),.64*Radius,.48*Depth);
        if(Rise>=1.6) {
            // The incident strip spans 2*HalfWidth by Column. Convolve
            // each uniform span (variance L^2/12) with the receiving
            // exp(-x^2/Sigma^2) pressure footprint (variance Sigma^2/2).
            const double Blur=6.*Sigma*Sigma;
            const double Aspect=FMath::Sqrt((4.*Lip.HalfWidth*Lip.HalfWidth+Blur)/(Column*Column+Blur));
            LiftRim(*this,Entry,Water.Current,Age,Radius,Rise,Depth,Dir(Run),Water.Current,FMath::Max(1.,Aspect));
        }
    }
    return Carried;
}

// A returning lip crosses the same cell in two valid mesh histories.
// Match the measured second arrival in a straight uniform stream.
// Call CrestWash before the foam deposit to isolate the pressure pair.
static bool CheckMovingTrough(FStreet& Stage,int Side)
{
    auto Pool=MakeUnique<FFlood>();
    constexpr float Depth=111.591f,Dt=1.f/24;
    constexpr double Wet=.005978,End=.375,Fall=163.572,Speed=780.;
    const V Run=V::ForwardVector*Side;
    // Bed and SurfaceZ are world heights. Only XY track the viewer.
    Pool->Origin=Flat(Stage.Player.Pos())-Run*(17.5*FFlood::Width);
    Pool->H.Init(0.f,FFlood::Cells);
    Pool->Qx=Pool->Qy=Pool->Bed=Pool->Froth=Pool->H;
    const V At=Run*1736.;
    const int Seat=Pool->CellAt(Pool->Origin+At);
    for(int y=-4;y<=4;++y) for(int x=-4;x<=4;++x) {
        const int i=Seat+x+y*FFlood::N;
        Pool->H[i]=Depth;
        Pool->Qx[i]=float(Side*Speed*Depth);
    }
    const double G=Pool->Gravity,Touch=End-Wet;
    FFlood::FBreaker Lip{};
    Lip.Age=float(End);Lip.Life=.8f;Lip.HalfWidth=79.f;Lip.FeedDepth=25.961f;
    Lip.Flow=Run*(.42*Speed);Lip.Throw=Run*(.58*Speed)+Up*(G*Touch-Fall);
    Lip.Foot=Pool->Origin+At+Up*Depth-(Lip.Flow+Lip.Throw-Up*(.5*G*Touch))*Touch;
    Lip.StartGap=Lip.TipAt(End-Dt,G).Z-Pool->Origin.Z-Depth;
    const V Tip=Lip.TipAt(End,G);
    const int Paid=Pool->CrestWash(Lip,Tip,Seat,Dt);
    UE_LOG(LogTemp,Display,TEXT("Travelling entry side %d start %.5f depth %.5f seat %d/%d wet %.7f waves %d"),
        Side,Lip.StartGap,Depth-Tip.Z,Paid,Seat,Lip.FirstWet,Pool->Bows.Num());
    if(Paid!=Seat||FMath::Abs(Lip.FirstWet-Wet)>.00001) return false;
    for(int n=0;n<3;++n) CarryWakes(*Pool,Dt);
    if(Pool->Bows.Num()!=2||!Pool->Landings.IsEmpty()) return false;
    const double Time=Wet+3.*Dt;
    Pool->Seconds=float(Time);
    const V Centre=At+Run*(Speed*Time);
    const auto& A=Pool->Bows[0];
    const auto& B=Pool->Bows[1];
    const double Miss=V::Dist2D(Centre,(A.Point+B.Point)*.5);
    UE_LOG(LogTemp,Display,TEXT("Travelling midpoint side %d miss %.5f age %.7f"),Side,Miss,A.Age);
    if(Miss>.01||FMath::Abs(A.Age-Time)>.00001) return false;
    // At one third wavelength ahead the two exact profiles are
    // above rest in sum. Both rays follow the centreline without shear.
    const V Ahead=Centre+Run*(2.*A.Radius/3.);
    auto Profile=[&](const FFlood::FBow& Bow,V Position) {
        const double Width=WakeWidth(Bow.Radius)+.18*Time*FMath::Sqrt(G*Bow.Radius/PI);
        const double U=((Position-Bow.Point)|Bow.Axis)/Width;
        return Bow.Pressure*FMath::Exp(-U*U)*(FMath::Cos(Bow.Phase)*(1.-2.*U*U)+
            FMath::Sqrt(3.)*FMath::Sin(Bow.Phase)*U);
    };
    const double SignedLoad=Profile(A,Ahead)+Profile(B,Ahead);
    bool Good=SignedLoad>0.&&Profile(A,Centre)+Profile(B,Centre)<0.;
    const int Lane=FFlood::N/2+Side*20;
    auto Read=[&](V AtSite) {return Pool->SurfaceZ(AtSite,Pool->CellAt(Pool->Origin+AtSite));};
    for(int Focus:{17,18}) {
        Pool->MeshX.Resolve(float(Side*Focus)*FFlood::Width,nullptr,1);
        // Compare both signs on the same sampling lattice, including
        // the same horizontal chop below the advancing pressure.
        Pool->Draw(Stage);
        const double WetA=Read(Centre),WetB=Read(Ahead);
        const int Steps=FMath::Abs(Pool->MeshX.Sample[Lane+Side]-Pool->MeshX.Sample[Lane]);
        auto Waves=MoveTemp(Pool->Bows);
        Pool->Draw(Stage);
        const double Hollow=WetA-Read(Centre),Roll=WetB-Read(Ahead);
        Pool->Bows=MoveTemp(Waves);
        Good&=Steps==FMath::Abs(Pool->MeshX.Sample[Lane+Side]-Pool->MeshX.Sample[Lane]);
        UE_LOG(LogTemp,Display,TEXT("Travelling trough side %d focus %d spans %d centre %.4f roll %.4f sign %.4f"),
            Side,Focus,Steps,Hollow,Roll,SignedLoad);
        Good&=Hollow<0.&&Roll>0.;
    }
    if(Pool->Sheet) Pool->Sheet->DestroyComponent();
    return Good;
}

// Follow the centre of impact with the uniform receiving current. Both
// opposed packets move out from this line. Their returning pressure
// must still depress the centre during these first three observations.
bool CheckGasReturn(const FFlood& Hit,FStreet& Stage,int Hz,int Side)
{
    if(Hit.Sheet||Hit.FallingFilm.Num()!=1||Hit.Bows.Num()!=2||Hit.H[FFlood::Source]<=0.f) return false;
    auto Pool=MakeUnique<FFlood>(Hit);
    const auto& Lip=Hit.FallingFilm[0];
    const V Current=V(Hit.Qx[FFlood::Source],Hit.Qy[FFlood::Source],0.)/Hit.H[FFlood::Source];
    const double Entry=double(Lip.ReturnedAt)-Lip.FirstWet;
    const V At=Flat(Lip.TipAt(Entry,Hit.Gravity)-Hit.Origin);
    const float Dt=1.f/Hz;
    bool Good=Hit.Gravity*Entry>Lip.Throw.Z&&Current.X*Side>0.;
    if(Hz==24) Good&=CheckMovingTrough(Stage,Side);
    for(int n=0;n<3;++n) {
        if(n) {
            Pool->Seconds+=Dt;
            CarryWakes(*Pool,Dt);
            Pool->Curl(Dt);
            Pool->AdvectFoam(Dt);
        }
        const double Wet=double(Lip.FirstWet)+n*Dt;
        const V Centre=At+Current*Wet;
        const int Cell=Pool->CellAt(Pool->Origin+Centre);
        if(Cell<0||Pool->FallingFilm.Num()!=1||Pool->Bows.Num()!=2) {Good=false;break;}
        const auto& Front=Pool->FallingFilm[0];
        const double Miss=V::Dist2D(Centre,V(Front.PrintAt.X,Front.PrintAt.Y,0.));
        // Compare the same wet mesh, chop and transported foam at one clock.
        auto Film=MoveTemp(Pool->FallingFilm);
        auto Waves=MoveTemp(Pool->Bows);
        Pool->Draw(Stage);
        const double FlatZ=Pool->SurfaceZ(Centre,Cell);
        Pool->Bows=MoveTemp(Waves);
        Pool->Draw(Stage);
        const double Liquid=Pool->SurfaceZ(Centre,Cell)-FlatZ;
        Pool->FallingFilm=MoveTemp(Film);
        Pool->Draw(Stage);
        const double Published=Pool->SurfaceZ(Centre,Cell)-FlatZ;
        UE_LOG(LogTemp,Display,TEXT("Gas return %d Hz side %d step %d wet %.7f miss %.5f liquid %.6f cap %.6f total %.6f cm"),
            Hz,Side,n,Wet,Miss,Liquid,Published-Liquid,Published);
        Good&=Miss<.01&&Liquid<0.&&Published>Liquid&&Published<0.;
    }
    if(Pool->Sheet) Pool->Sheet->DestroyComponent();
    return Good;
}

// Set the pool level from the tip's ballistic drop, then measure the
// column against an independent fall through that same vertical distance.
bool CheckCrestEntryEnergy()
{
    FFlood Pool;
    constexpr float Level=115.f;
    Pool.H.Init(Level,FFlood::Cells);
    Pool.Bed.Init(0.f,FFlood::Cells);
    Pool.Qx=Pool.Qy=Pool.Bed;
    const double G=Pool.Gravity;
    bool Good=true;
    for(int Rate:{24,120}) {
        const float Dt=1.f/Rate;
        constexpr double End=.75;
        const double Wet=.25*Dt;
        // Free, uniform, tapered, met this tick, rising partner.
        struct FTrial { double Met,Launch,Kick,Mean; };
        const FTrial Trials[]={{0.,245.,0.,0.},{.5,245.,140.,140.},{.5,245.,140.,40.},
            {End-.75*Dt,245.,140.,40.},{.25,345.,-90.,-40.}};
        for(const auto& [Met,Launch,Kick,Mean]:Trials) {
            const double T=End-Wet-Met;
            const double Fall=G*Met-Launch;
            const double Drop=T*(Fall-Kick+.5*G*T);
            FFlood::FBreaker Lip{};
            Lip.Foot=V(-480.*End,0.,Level+Drop-Met*(Launch-.5*G*Met));
            Lip.Flow=V::ZeroVector; Lip.Throw=V(480.,0.,Launch);
            Lip.Age=float(End); Lip.HalfWidth=80.f; Lip.FeedDepth=25.f;
            Lip.SupplyLine.Emplace();
            Lip.MetAt=Met; Lip.MetFeed=Met>0.?.2:0.;
            Lip.KickZ=Kick; Lip.MeanKickZ=Mean;
            Lip.StartGap=Lip.TipAt(FMath::Max(Met,End-Dt),G).Z-Level;
            const auto Hit=CrestEntry(Pool,Lip,Lip.TipAt(End,G),FFlood::Source,Dt);
            if(!Hit||Hit->Bank||FMath::Abs(Hit->Age-Wet)>.000001) return false;
            const double Expected=Kick>Mean?FMath::Sqrt(FMath::Square(Fall-Mean)+2.*G*Drop):Fall-Mean+G*T;
            UE_LOG(LogTemp,Display,TEXT("Water entry %d Hz meet %.5f tip %.2f mean %.2f paid %.4f expected %.4f"),
                Rate,Met,Kick,Mean,Hit->Down,Expected);
            Good&=FMath::Abs(Hit->Down-Expected)<.001;
        }
    }
    // A flat free surface over an 8% ramp. Uniform horizontal speed
    // implies w = u * slope at every depth, including the free surface.
    // Hold the fall speed fixed, then move both columns together.
    constexpr float Depth=160.f;
    constexpr int Seat=FFlood::Source;
    Pool.H.Init(Depth,FFlood::Cells);
    for(int Side:{-1,1}) for(int Grade:{-1,0,1}) {
        const V Run=V::ForwardVector*(500.*Side);
        const double Rise=40.*Grade;
        for(int j=-1;j<=1;++j) {
            Pool.Bed[Seat+j]=float(.08*FFlood::Width*j*Side*Grade);
            Pool.H[Seat+j]=Depth-Pool.Bed[Seat+j];
            Pool.Qx[Seat+j]=float(Run.X*Pool.H[Seat+j]);
        }
        const double Measured=Pool.PeelRise(Pool.Origin+Up*Depth,20.);
        for(bool Together:{false,true}) for(int Hz:{24,60,120}) {
            if(Together&&!Grade) continue;
            const float Dt=1.f/Hz;
            constexpr double End=.4375;
            const double Wet=.5*Dt,At=End-Wet,Fall=170.-(Together?Rise:0.);
            FFlood::FBreaker Lip{};
            Lip.Age=float(End);Lip.Life=.8f;Lip.HalfWidth=74.f;Lip.FeedDepth=20.f;
            Lip.Flow=Run*.42;Lip.Throw=Run*.58+Up*(G*At-Fall);
            Lip.Foot=Pool.Origin-Run*At+Up*(Depth-Rise*Wet-At*(Lip.Throw.Z-.5*G*At));
            Lip.StartGap=Lip.TipAt(End-Dt,G).Z-(Depth-Rise*Dt);
            const auto Hit=CrestEntry(Pool,Lip,Lip.TipAt(End,G),Seat,Dt);
            if(!Hit||Hit->Bank||Hit->Seat!=Seat||FMath::Abs(Hit->Age-Wet)>.000001) return false;
            const auto Press=EntryPress(Lip,*Hit,G);
            // Recover the incident speed from the two outgoing packets.
            // At 210 cm/s the shared speed is 23.33, below either cap.
            const double Paid=(Depth+20.)*Press.Lift*Press.Rate/20.;
            const double Closing=Hit->Close-G*Hit->Age;
            UE_LOG(LogTemp,Display,TEXT("Crest receiver %d Hz side %d fall %.3f pool %.3f close %.3f paid %.3f"),
                Hz,Side,Fall,Measured,Closing,Paid);
            Good&=FMath::Abs(Measured-Rise)<.001&&FMath::Abs(Closing-(Fall+Rise))<.001&&
                FMath::Abs(Paid-(Fall+Rise))<.001;
        }
    }
    return Good;
}

// The nozzle's detail grid ends well upstream of a moving swimmer.
// Keep returning spray in the moving fine mesh, with a gravity wave
// four fine intervals wide. The original impact supplies all its work.
void FFlood::ReturnDrop(V Point,float Crest,float Age,V Focus)
{
    if(Crest<=.028f||V::DistSquared2D(Point,Focus)>=FMath::Square(3.*Width)) return;
    const int Base=CellAt(Origin+Point);
    if(Base<0||H[Base]<=.47f) return;
    constexpr float Scale=4.f*PitchCm;
    constexpr float K=2.f*PI/Scale;
    const float Rate=FMath::Sqrt(Gravity/K*FMath::Tanh(K*H[Base]));
    // Integral of the squared initial profile = 3 pi R^2 / 35.
    const float Height=FMath::Min(.51f*H[Base],Crest*(3.f*PitchCm/Scale)*FMath::Sqrt(35.f/(3.f*PI)));
    const V Drift=V(Qx[Base],Qy[Base],0.)/H[Base];
    const FRing Drop{Point+Drift*Age,Drift,Age,Scale,Height,Rate};
    if(DropWaves.Num()<32) {
        DropWaves.Add(Drop);
        return;
    }
    // One bit per active impulse in each surface tile. Prefer the
    // strongest remaining signal in the densest part of the mesh.
    auto Score=[&](const FRing& R) {
        return R.Amplitude/(1.+R.Age*R.Speed/Scale+V::DistSquared2D(Focus,R.Point)/FMath::Square(Width));
    };
    int Least=0;
    for(int j=1;j<DropWaves.Num();++j)
        if(Score(DropWaves[j])<Score(DropWaves[Least])) Least=j;
    if(Score(Drop)>Score(DropWaves[Least])) DropWaves[Least]=Drop;
}

static double DropLift(double Diameter,double Speed,float Gravity,bool Nozzle)
{
    const double Volume=PI*Diameter*Diameter*Diameter/6.;
    // A nozzle impact also supplies the rising sheet.
    const double Energy=(Nozzle?.018:.08)*Volume*FMath::Square(Speed);
    return FMath::Sqrt(Energy/(Gravity*9.*PitchCm*PitchCm));
}

// The static wind ray ends on the first solid. Keep its full flight
// time even where the moving surface catches the drop before then.
double FStreet::FRainPath::Waterline(TArrayView<FFlood> Pools,V From,V At,V Focus,double Speed,float Dt,double Diameter)
{
    if(Entered) return 0.;
    FFlood* Receiver=nullptr;
    double Level=End.Z;
    auto Open=[](const FFlood& Pool,int k) {
        return k>=0&&Pool.H[k]>.47f&&Pool.Bed[k]<1499.f&&(Pool.Aperture.IsEmpty()||Pool.Aperture[k]>0.f);
    };
    for(auto& Pool:Pools) {
        const int k=Pool.CellAt(At);
        if(!Open(Pool,k)) continue;
        const double Surface=Pool.SurfaceZ(At-Pool.Origin,k);
        if(Surface>Level&&Surface>Pool.Bed[k]) {
            Level=Surface;
            Receiver=&Pool;
        }
    }
    if(!Receiver) return DBL_MAX;
    if(At.Z>Level) return At.Z-Level;
    Entered=true;
    // Initial placement below water has no incoming stroke. Rain
    // alone must not keep publishing a resting pool on every frame.
    if(Dt<=0.f||(Receiver->Seconds>=SettleAfter&&Receiver->Remaining<=0.f&&
        Receiver->Runoff<=0.f&&!Receiver->Immersed&&Receiver->Bows.IsEmpty())) return 0.;
    // Interpolate signed gaps, not just height. A wind ray can move
    // several centimetres uphill or downhill within one frame.
    const int Prior=Receiver->CellAt(From);
    const double Above=From.Z-(Open(*Receiver,Prior)?Receiver->SurfaceZ(From-Receiver->Origin,Prior):Level);
    if(Above<=0.) return 0.;
    const V Hit=FMath::Lerp(From,At,Above/(Above+(Level-At.Z)));
    if(!Open(*Receiver,Receiver->CellAt(Hit))) return 0.;
    const float Age=float(FMath::Max(0.,Dt-(From.Z-Hit.Z)/Speed));
    const float Crest=float(DropLift(Diameter,Speed,Receiver->Gravity,false));
    Receiver->ReturnDrop(Flat(Hit-Receiver->Origin),Crest,Age,Flat(Focus-Receiver->Origin));
    return 0.;
}

double FFlood::DropHeight(V Point,uint32 Returns) const
{
    const int Receiver=CellAt(Origin+Point);
    if(Receiver<0||H[Receiver]<=.12f) return 0.;
    double ShortWave=0.;
    for(;Returns;Returns&=Returns-1) {
        const int k=FMath::CountTrailingZeros(Returns);
        if(k>=DropWaves.Num()) break;
        const auto& Pulse=DropWaves[k];
        const double T=Pulse.Speed*Pulse.Age/Pulse.Radius;
        const double Q=V::Dist2D(Point,Pulse.Point)/Pulse.Radius,X=Q-T;
        if(FMath::Abs(X)>=1.) continue;
        // The entire footprint spans at most one cell radius. Do
        // not cross a diagonal when both paths run over dry land.
        const int Centre=CellAt(Origin+Pulse.Point);
        if(Centre<0||H[Centre]<=.12f) continue;
        if(H[Centre/N*N+Receiver%N]<=.12f&&H[Receiver/N*N+Centre%N]<=.12f) continue;
        // Radial divergence of -q(1-x^2)^3/2. The hollow and the
        // moving lip have opposite and equal integrated volume.
        const double Edge=1.-X*X,Spread=1.+2.5*T;
        const double Height=Pulse.Amplitude*(1.-FMath::SmoothStep(1.25,2.,T))/(Spread*FMath::Sqrt(Spread));
        ShortWave+=Height*Edge*Edge*(3.*Q*X-Edge);
    }
    return ShortWave;
}

float FFlood::RippleAt(V Point) const
{
    if(Heave.IsEmpty()) return 0.f;
    const double Far=FMath::Max(FMath::Abs(Point.X),FMath::Abs(Point.Y))/Width;
    if(Far>=DetailRadius) return 0.f;
    const float Border=1.-FMath::SmoothStep(double(DetailRadius-1),double(DetailRadius),Far);
    return Border*DetailSample(Heave,Point.X/PitchCm+MidPoint,Point.Y/PitchCm+MidPoint);
}

void FFlood::DepositDye(V Point,V Size,double Mass)
{
    const V Local=Point-Origin;
    const double X=Local.X/PitchCm+MidPoint,Y=Local.Y/PitchCm+MidPoint;
    const double Radius=FMath::Max(1.,.24*FMath::Sqrt(Size.X*Size.Y)/PitchCm);
    const double Support=Radius*2.7;
    const int x0=FMath::Max(0,FMath::FloorToInt(X-Support)),x1=FMath::Min(DetailEdge-1,FMath::CeilToInt(X+Support));
    const int y0=FMath::Max(0,FMath::FloorToInt(Y-Support)),y1=FMath::Min(DetailEdge-1,FMath::CeilToInt(Y+Support));
    if(x1<x0||y1<y0) return;
    if(Filaments.IsEmpty()) Filaments.Init(0.f,DetailEdge*DetailEdge);
    const double Amount=Mass/(2.*PI*FMath::Square(Radius*PitchCm));
    for(int y=y0;y<=y1;y++) for(int x=x0;x<=x1;x++) {
        const double D2=FMath::Square(x-X)+FMath::Square(y-Y);
        Filaments[y*DetailEdge+x]+=Amount*FMath::Exp(-.5*D2/FMath::Square(Radius));
    }
}

// Backtrace the pigment image in the resolved current, then apportion
// the measured column from each wet node over its interpolation patch.
// Neighbouring patches overlap. Their linear weights sum to one even
// at a moving front. No extra water or pigment enters the solver.
void FFlood::TransportDye(double Dt)
{
    if(Filaments.IsEmpty()) return;
    if(Dye.IsEmpty()) { Filaments.Reset();NextFilaments.Reset();return; }
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Flood_Pigment);
    NextFilaments.SetNumUninitialized(Filaments.Num());
    constexpr int BaseCell=Source-DetailRadius*(N+1);
    auto Lane=[](int x){return FMath::Clamp((x+.5f)/Divisions-.5f,0.f,float(SideCells-1));};
    ParallelFor(TEXT("TraceDye"),DetailEdge,12,[&](int y) {
        const float Y=Lane(y);
        const int iy=int(Y);
        for(int x=0;x<DetailEdge;x++) {
            const float X=Lane(x);
            const int ix=int(X),p=y*DetailEdge+x;
            const int k=BaseCell+iy*N+ix;
            auto Blend=[&](const TArray<float>& Field) {
                return FMath::Lerp(FMath::Lerp(Field[k],Field[k+1],X-ix),
                    FMath::Lerp(Field[k+N],Field[k+N+1],X-ix),Y-iy);
            };
            const float Water=Blend(H);
            if(Water<.01f) {NextFilaments[p]=0.f;continue;}
            const double Travel=Dt/(Water*PitchCm);
            NextFilaments[p]=DetailSample(Filaments,x-Blend(Qx)*Travel,y-Blend(Qy)*Travel);
        }
    });
    Filaments.Init(0.f,DetailEdge*DetailEdge);
    bool Stained=false;
    for(int y=0;y<SideCells;y++) for(int x=0;x<SideCells;x++) {
        const int i=BaseCell+y*N+x;
        const double Mean=Dye[i]*H[i];
        if(Mean<=1.e-7) continue;
        Stained=true;
        const int x0=FMath::Max(0,x*Divisions-Divisions/2),x1=FMath::Min(DetailEdge,x*Divisions+3*Divisions/2);
        const int y0=FMath::Max(0,y*Divisions-Divisions/2),y1=FMath::Min(DetailEdge,y*Divisions+3*Divisions/2);
        auto Visit=[&](auto Action) {
            for(int j=y0;j<y1;j++) {
                const double Wy=1.-FMath::Abs(Lane(j)-y);
                for(int l=x0;l<x1;l++) {
                    const double Weight=Wy*(1.-FMath::Abs(Lane(l)-x));
                    Action(j*DetailEdge+l,Weight);
                }
            }
        };
        double Sum=0.;
        Visit([&](int p,double Weight){Sum+=Weight*NextFilaments[p];});
        const double Average=Sum/(Divisions*Divisions);
        // Keep a small mixed fraction. In newly wetted cells where
        // there was no prior image, the resolved flux sets the colour.
        const double Gain=Average>1.e-9?.96*Mean/Average:0.;
        const double Base=Mean-Average*Gain;
        Visit([&](int p,double Weight) {
            Filaments[p]+=Weight*(Base+NextFilaments[p]*Gain);
        });
    }
    if(!Stained) {Filaments.Reset();NextFilaments.Reset();}
}

double FFlood::ResolvedPigment() const
{
    double Total=0.;
    for(float Value:Filaments) Total+=Value;
    return Total/(Divisions*Divisions);
}

void FFlood::Wash(FStreet& S,float Dt)
{
    if(S.Tune.WashRate<=0) return;
    TArray<UPrimitiveComponent*,TInlineAllocator<16>> Spent;
    for(auto& [M,Part]:S.Parts) {
        if(Part.Kind!=FPart::Stain) continue;
        Part.Center=M->GetComponentLocation();
        const int i=CellAt(Part.Center);
        if(i<0||H[i]<.5f||Part.Center.Z>Bed[i]+H[i]||Part.Center.Z<Bed[i]-3.) continue;
        const double Speed=FMath::Sqrt(Qx[i]*Qx[i]+Qy[i]*Qy[i])/H[i];
        const double Shear=FMath::Max(0.,Speed-7.)*FMath::SmoothStep(.5,4.,double(H[i]));
        const float Loss=FMath::Min(Part.Residue,float(S.Tune.WashRate*Dt*Shear/(77.+Part.Size.Y*2.7)));
        if(Loss<=0) continue;
        // Transport pigment separately so erosion cannot create water or change momentum.
        const double CellArea=Width*Width*Channel.Scale[i%N]*Channel.Scale[i/N];
        if(Dye.IsEmpty()) Dye.Init(0.f,Cells);
        const double Shed=Loss*Part.Size.X*Part.Size.Y*8.6;
        Dye[i]=FMath::Min(1.,Dye[i]+Shed/(CellArea*H[i]));
        DepositDye(Part.Center,Part.Size,Shed);
        Part.Residue-=Loss;
        if(Part.Residue<=.001f) Spent.Add(M);
        else S.WashFilm(M,Part.Residue);
        S.Dirty=true;
    }
    for(auto* M:Spent) S.Remove(M);
    if(S.FloodRun&&Spent.Num())
        UE_LOG(LogTemp,Display,TEXT("Current lifted %d deposits at %.2f s"),Spent.Num(),Seconds);
}

void FFlood::AdvanceSwell(float Dt)
{
    if(!(Dt>0.f)||Gravity<=0.f) return;
    if(SwellRun.IsEmpty()) {
        // A shallow stream still transports the short ripples. Start
        // their history at the same wet threshold used by the integrator.
        if(!H.ContainsByPredicate([](float Depth){return Depth>=1.f;})) return;
        SwellRun.SetNumZeroed(Cells);
    }
    // At a fixed knot the frequency shift is k dot u. Only this
    // interval uses this speed. A closed gate affects the next
    // discharge, while drying actually breaks the phase history.
    for(int k=0;k<Cells;++k) {
        if(H[k]>=1.f) SwellRun[k]+=FVector2f(Qx[k],Qy[k])*(Dt/H[k]);
        else SwellRun[k]=FVector2f::ZeroVector;
    }
}

void FFlood::AdvectFoam(float Dt)
{
    // Transport the previous phase before adding this interval's drift.
    // The volume step has finished with its two momentum scratch arrays.
    const bool CarryPhase=Dt>0.f&&Gravity>0.f&&!SwellRun.IsEmpty();
    if(CarryPhase||!FallingFilm.IsEmpty()) Dx.SetNumUninitialized(Cells);
    if(CarryPhase) Dy.SetNumUninitialized(Cells);
    if(Froth.IsEmpty()) Froth.Init(0,Cells);
    NextFroth.Init(0,Cells);
    // One sweep along each street axis, using the existing flux scratch.
    // Keep the phase history on its original two-dimensional backtrace.
    auto& AcrossAir=Transfer;
    AcrossAir.Init(0,Cells);
    struct FFootprint {
        int Row,Column,Corner;
        float Tx,Ty;
    };
    auto Wet=[&](int k) {return H[k]>=1.f&&Bed[k]<1499.f;};
    auto Open=[&](int k) {return Wet(k)&&(Aperture.IsEmpty()||Aperture[k]>0.f);};
    auto Footprint=[&](int i,int X,int Y,float U,float W) {
        const int Column=U!=0.f&&Wet(i+X)?i+X:i;
        const int Row=W!=0.f&&Wet(i+Y)?i+Y:i;
        const int Both=Column+Row-i;
        const int Corner=Wet(Both)?Both:i;
        const float DX=FMath::Abs(Channel.Position[i%N]-Channel.Position[(i+X)%N]);
        const float DY=FMath::Abs(Channel.Position[i/N]-Channel.Position[(i+Y)/N]);
        return FFootprint{Row,Column,Corner,FMath::Min(1.f,FMath::Abs(U)*Dt/DX),
            FMath::Min(1.f,FMath::Abs(W)*Dt/DY)};
    };
    // Each face transfers the same physical strip on both sides.
    // Count only velocity directed into the face. Water moving away
    // cannot pull a stationary patch forward, and opposing flows cancel.
    auto FaceSpeed=[&](int Left,int Right,const TArray<float>& Flux) {
        return FMath::Max(0.f,Flux[Left]/H[Left])+FMath::Min(0.f,Flux[Right]/H[Right]);
    };
    auto ShiftFoam=[&](int Row,int Stride,const TArray<float>& Air,const TArray<float>& Flux,float* Flow) {
        int Low=N,High=-1;
        for(int p=2;p<N-1;++p) {
            const int Right=Row+Stride*p,Left=Right-Stride;
            if((Air[Left]<=0.f&&Air[Right]<=0.f)||!Open(Left)||!Open(Right)) continue;
            const float West=Channel.Scale[p-1],East=Channel.Scale[p];
            const float Speed=FaceSpeed(Left,Right,Flux);
            if(Speed==0.f) continue;
            const int Axis=Speed>0.f?Stride:-Stride;
            const int From=Speed>0.f?Left:Right,To=From+Axis;
            const float Donor=Air[From];
            if(Donor<=0.f) continue;
            const float Span=Width*(Speed>0.f?West:East);
            const float Travel=FMath::Min(1.f,FMath::Abs(Speed)*Dt/Span);
            // Use the ordinary Superbee slope on resolved fronts.
            float Send=Travel*Donor;
            if(Open(From-Axis)) {
                const float Back=Donor-Air[From-Axis],Front=Air[To]-Donor;
                if(Back*Front>0.f) {
                    // A single wet knot can carry a narrow bubble peak.
                    // If the rise into it exceeds the variation between
                    // the two outer samples, the next slope turns back.
                    // Use the full bounded contact flux there. Both
                    // faces retain the same donor and capacity limits.
                    const int Peak=Front>0.f?To:From-Axis;
                    const int Along=Stride==1?Peak%N:Peak/N;
                    const int Beyond=Peak+(Front>0.f?Axis:-Axis);
                    const bool Compact=Along>0&&Along+1<N&&Open(Beyond)&&
                        Air[Peak]-Donor>FMath::Abs(Air[Beyond]-Air[Front>0.f?From-Axis:To]);
                    float Limit=FMath::Min((1.f-Travel)*FMath::Abs(Back),Travel*FMath::Abs(Front));
                    if(!Compact) Limit=FMath::Min(Limit,.5f*Travel*(1.f-Travel)*FMath::Max(FMath::Abs(Back),FMath::Abs(Front)));
                    Send+=FMath::Sign(Front)*Limit;
                }
            }
            Flow[p]=FMath::Sign(Speed)*Span*Send;
            // Where velocity reverses, share either the available air
            // or the remaining room between the two opposing faces.
            if(Flow[p-1]*Flow[p]<0.f) {
                const float Budget=Width*West*(Speed>0.f?Air[Left]:1.f-Air[Left]);
                const float Share=FMath::Min(1.f,Budget/FMath::Abs(Flow[p]-Flow[p-1]));
                Flow[p-1]*=Share;Flow[p]*=Share;
            }
            Low=FMath::Min(Low,p-1);High=p;
        }
        // A through-flow can receive only what fits after its own
        // delivery. Resolve back pressure from each end of the lane.
        for(int p=High;p>=Low;--p) if(Flow[p]>0.f)
            Flow[p]=FMath::Min(Flow[p],FMath::Max(0.f,Width*Channel.Scale[p]*(1.f-Air[Row+Stride*p])+Flow[p+1]));
    };
    const double Decay=-1.76*Dt;
    auto Survival=[&](int i) {
        const double Roll=FMath::Min(2.,FMath::Abs(WaterSpin(*this,i)));
        return float(FMath::Exp(Decay/(1.+Roll)));
    };
    auto Birth=[&](int i,float U,float W,int X,int Y) {
        const float Kinetic=U*U+W*W;
        float Breaking=0.f;
        if(Kinetic>154.f*154.f) {
            // Bubbles form where a face arrests the incident flow. A
            // falling sheet accelerates along its face until it meets
            // slower water. Depth change alone bleached the entire drop.
            auto Loss=[&](int Next,float Into,const TArray<float>& Flux) {
                if(Into==0.f) return 0.f;
                const float Out=Open(Next)?FMath::Max(0.f,FMath::Sign(Into)*Flux[Next]/H[Next]):0.f;
                const float Lost=Into*Into-Out*Out;
                const float Rise=(Bed[Next]+H[Next])-(Bed[i]+H[i]);
                const float Impact=FMath::Max(0.f,Lost)*FMath::SmoothStep(14.f,78.f,FMath::Abs(Rise));
                // The tongue can accelerate across the road even as
                // the bed arrests its descent. At the toe, compare the
                // vertical speeds implied by the two surface grades.
                const int Behind=2*i-Next;
                if(!Open(Behind)) return Impact;
                const float Fall=(Bed[Behind]+H[Behind])-(Bed[i]+H[i]);
                if(Fall<=14.f) return Impact;
                const int Lane=FMath::Abs(Next-i)==1?i%N:i/N;
                const int Sign=Next>i?1:-1;
                const float RunIn=FMath::Abs(Channel.Position[Lane]-Channel.Position[Lane-Sign]);
                const float RunOut=FMath::Abs(Channel.Position[Lane+Sign]-Channel.Position[Lane]);
                const float Ratio=FMath::Max(0.f,-Rise)*RunIn/(Fall*RunOut);
                if(Ratio>=1.f) return Impact;
                // A gentler slope can still carry a faster descent.
                // Bound the old turn by the loss of downward speed
                // squared, using velocity and grade at each face.
                const float Incoming=FMath::Max(0.f,FMath::Sign(Into)*Flux[Behind]/H[Behind]);
                const float DownIn=.5f*(Incoming+FMath::Abs(Into))*Fall/RunIn;
                const float DownOut=.5f*(Out+FMath::Abs(Into))*FMath::Max(0.f,-Rise)/RunOut;
                const float Turn=FMath::Min(Into*Into*(1.f-Ratio*Ratio),DownIn*DownIn-DownOut*DownOut)
                    *FMath::SmoothStep(14.f,78.f,Fall);
                return FMath::Max(Impact,Turn);
            };
            const float Arrest=Loss(i-X,U,Qx)+Loss(i-Y,W,Qy);
            Breaking=FMath::SmoothStep(154.f,610.f,FMath::Sqrt(Kinetic))*Arrest/Kinetic;
        }
        return Breaking;
    };
    auto Opening=[&](int k) {
        return k>=0&&k<Cells&&k%N!=0&&k%N!=N-1&&k/N!=0&&k/N!=N-1?RunoutFraction(k):0.f;
    };
    // A crest leaves a narrow mark inside a wider foam patch. Carry
    // that mark on the air which actually crosses each face. Net change
    // in the destination can be zero even at full through-flow.
    struct FMark {
        FBreaker* Lip;
        int From,Seat;
        double Area;
    };
    TArray<FMark,TInlineAllocator<8>> Marks;
    if(Dt>0.f) for(auto* Pool:{&FallingFilm,&SurfacePrints}) for(auto& Lip:*Pool) {
        if(Lip.PrintAir<=0.f||Lip.Age<=Lip.ReturnedAt) continue;
        const V Mark(Lip.PrintAt.X,Lip.PrintAt.Y,0.);
        const int From=CellAt(Origin+Mark);
        if(Opening(From)<=0.f) { Lip.PrintAir=0.f;continue; }
        const V Drift=FWaterQuad(From,Mark).Line(*this,From).Current*Dt;
        Lip.PrintAt+=FVector2f(float(Drift.X),float(Drift.Y));
        const int Seat=CellAt(Origin+V(Lip.PrintAt.X,Lip.PrintAt.Y,0.));
        if(Opening(Seat)<=0.f||FMath::Abs(Seat%N-From%N)>1||FMath::Abs(Seat/N-From/N)>1||
            Opening(From/N*N+Seat%N)<=0.f||Opening(Seat/N*N+From%N)<=0.f) {
            Lip.PrintAir=0.f;continue;
        }
        Marks.Add({&Lip,From,Seat,WaterCellArea(From)*FMath::Min(Froth[From],Lip.PrintAir)});
    }
    for(int Pass=0;Pass<2;Pass++) for(int Lane=1;Lane<N-1;++Lane) {
        const auto& Air=Pass?AcrossAir:Froth;
        const int Row=Pass?Lane:Lane*N,Stride=Pass?N:1;
        float Flow[N]{};
        ShiftFoam(Row,Stride,Air,Pass?Qy:Qx,Flow);
        for(int p=1;p<N-1;++p) {
            const int i=Row+Stride*p;
            if(!Wet(i)) continue;
            const float U=Qx[i]/H[i],W=Qy[i]/H[i];
            const int X=U<0?1:-1,Y=W<0?N:-N;
            if(CarryPhase) {
                if(!Pass) {
                    // A gate limits the next discharge, not the motion already
                    // in the wet columns. Dry banks still stop the backtrace.
                    const auto From=Footprint(i,X,Y,U,W);
                    const auto Run=FMath::Lerp(FMath::Lerp(SwellRun[i],SwellRun[From.Column],From.Tx),
                        FMath::Lerp(SwellRun[From.Row],SwellRun[From.Corner],From.Tx),From.Ty);
                    Dx[i]=Run.X;Dy[i]=Run.Y;
                } else SwellRun[i]=FVector2f(Dx[i],Dy[i]);
            }
            if(!Open(i)) continue;
            const float Span=Width*Channel.Scale[p];
            if(Flow[p+1]<0.f)
                Flow[p+1]=FMath::Max(Flow[p+1],FMath::Min(0.f,Flow[p]-Span*(1.f-Air[i])));
            float Trail=FMath::Clamp(Air[i]+(Flow[p]-Flow[p+1])/Span,0.f,1.f);
            if(!Pass) {AcrossAir[i]=Trail;continue;}
            // This cell's phase has been consumed. Keep its actual
            // incoming film here for the returning-strip credit below.
            if(!FallingFilm.IsEmpty()) Dx[i]=Trail;
            const float Breaking=Birth(i,U,W,X,Y);
            // Recirculation keeps existing air near the surface longer.
            // It cannot entrain bubbles in otherwise clear water.
            if(Trail>Breaking) Trail*=Survival(i);
            NextFroth[i]=FMath::Max(Trail,Breaking);
        }
        // Both directions of back pressure are now settled for this
        // lane. Use the same signed face strips as the volume update.
        for(auto& Mark:Marks) {
            if(Mark.Area<=0.||Lane!=(Pass?Mark.Seat%N:Mark.From/N)) continue;
            const int A=Pass?Mark.From/N:Mark.From%N;
            const int B=Pass?Mark.Seat/N:Mark.Seat%N;
            const int Donor=Row+Stride*A;
            const double WidthAcross=Width*Channel.Scale[Lane];
            const float Retained=Width*Channel.Scale[A]*Air[Donor]-
                FMath::Max(0.f,-Flow[A])-FMath::Max(0.f,Flow[A+1]);
            const float Carried=B>A?Flow[B]:B<A?-Flow[A]:Retained;
            Mark.Area=FMath::Clamp(WidthAcross*Carried,0.,Mark.Area);
        }
    }
    // The plunging strip holds part of its first bubble patch while
    // younger rows land. Return only air the faster current swept past
    // the contact this step. Do not spend the impact a second time.
    for(auto& Lip:FallingFilm) {
        const double Hit=Lip.ReturnedAt;
        if(Dt<=0.f||Hit<=0.||Lip.Age<=Hit||Lip.FallDt<=0.f||Lip.StartGap<0.||Lip.HalfWidth<=0.f) continue;
        const double Feed=Lip.Pulse(Lip.Throw.Size());
        if(Feed<=0.) continue;
        const double Active=FMath::SmoothStep(.14,.55,1.-(Lip.Age-Hit-.5*Dt)/Feed);
        const V At=Lip.Foot+Lip.Flow*(Lip.Age-Dt)+(Lip.Throw-Up*(.5*Gravity*Hit))*Hit+Up*Lip.MeetRise(Hit);
        const int Seat=CellAt(At);
        const float SeatOpen=Opening(Seat);
        if(SeatOpen<=0.f||Froth[Seat]<=NextFroth[Seat]||At.Z>SurfaceZ(At-Origin,Seat)) continue;
        const double Area=WaterCellArea(Seat);
        const double Decayed=Froth[Seat]*Survival(Seat);
        const double Lost=(Decayed-NextFroth[Seat])*Area;
        if(Lost<=0.) continue;
        double Held=0.;
        for(int LaneStep:{1,N}) {
            const double Drift=LaneStep==1?Lip.Flow.X:Lip.Flow.Y;
            if(Drift==0.) continue;
            const int Forward=Seat+(Drift>0.?LaneStep:-LaneStep);
            const double Slip=FMath::Sign(Drift)*((LaneStep==1?Qx[Seat]:Qy[Seat])/H[Seat]-Drift);
            // Use the same opening accepted by the falling crest. A
            // submerged body narrows the available width on either side.
            const float Section=FMath::Min(SeatOpen,Opening(Forward));
            if(Slip<=0.||Section<=0.f||Froth[Seat]<=Froth[Forward]) continue;
            // Protect the old receiver, the other axis and any new
            // local break. A converging stream can fill the receiver
            // from either end. Do not recover an ambiguous deposit.
            const float U=Qx[Forward]/H[Forward],W=Qy[Forward]/H[Forward];
            const int X=U<0.f?1:-1,Y=W<0.f?N:-N;
            if((LaneStep==1?U:W)*Drift<=0.) continue;
            const int Opposite=Forward+(Forward-Seat);
            if(Open(Opposite)&&(LaneStep==1?Qx[Opposite]:Qy[Opposite])*Drift<0.) continue;
            const float Credit=LaneStep==1?AcrossAir[Forward]-Froth[Forward]:Dx[Forward]-AcrossAir[Forward];
            if(Credit<=0.f) continue;
            float Prior=Froth[Forward];
            if(LaneStep==1) {
                if(W!=0.f) Prior=FMath::Max(Prior,AcrossAir[Forward+Y]);
            } else {
                Prior=FMath::Max(Prior,AcrossAir[Forward]);
                if(Qx[Seat]!=0.f) Prior=FMath::Max(Prior,Froth[Seat+(Qx[Seat]<0.f?1:-1)]);
            }
            const float Keep=Survival(Forward);
            const float Gain=FMath::Min(Credit*Keep,NextFroth[Forward]-FMath::Max(Prior,Birth(Forward,U,W,X,Y)));
            if(Gain<=0.f||NextFroth[Forward]>Dx[Forward]*Keep) continue;
            const double Span=FMath::Min(2.*Lip.HalfWidth,double(Width*Channel.Scale[LaneStep==1?Seat/N:Seat%N]));
            const double Swept=Active*Span*Section*Slip*Dt*(Froth[Seat]-Froth[Forward]);
            const double CarryArea=WaterCellArea(Forward);
            const double Return=FMath::Min3(FMath::Max(0.,Lost-Held),Swept,CarryArea*Gain);
            NextFroth[Forward]-=float(Return/CarryArea);
            Held+=Return;
        }
        if(Held<=0.) continue;
        // Only the part of either wet wing outside the central cell
        // can spread the returned air sideways. Clip at a closed bank.
        const V Side=Up^Dir(Lip.Flow);
        const bool AcrossX=FMath::Abs(Side.X)>FMath::Abs(Side.Y);
        const int Stride=AcrossX?1:N;
        const double Pitch=Width*Channel.Scale[AcrossX?Seat%N:Seat/N];
        const double Position=(At-AtCell(Seat))[AcrossX?0:1];
        const double Reach=Lip.HalfWidth*FMath::Abs(AcrossX?Side.X:Side.Y);
        double Centre=Held;
        for(int Bank:{-1,1}) {
            const int To=Seat+Bank*Stride;
            const double Beyond=Reach-.5*Pitch+Bank*Position;
            const float WingOpen=Opening(To);
            if(Beyond<=0.||WingOpen<=0.f) continue;
            const double Head=Lip.Inlet[Bank*(AcrossX?Side.X:Side.Y)>0.?1:0].Head;
            const double WingArea=WaterCellArea(To);
            const double Share=FMath::Min(Held*Head*Beyond*WingOpen/(2.*Reach),WingArea*(1.-NextFroth[To]));
            NextFroth[To]+=float(Share/WingArea);
            Centre-=Share;
        }
        NextFroth[Seat]+=float(Centre/Area);
    }
    for(const auto& Mark:Marks) {
        const int Seat=Mark.Seat;
        const float U=Qx[Seat]/H[Seat],W=Qy[Seat]/H[Seat];
        const float NewAir=Birth(Seat,U,W,U<0.f?1:-1,W<0.f?N:-N);
        const float Drain=Survival(Seat);
        Mark.Lip->PrintSurvival*=Drain;
        const float Carried=float(Mark.Area/WaterCellArea(Seat))*Drain;
        Mark.Lip->PrintAir=FMath::Clamp(NextFroth[Seat]-NewAir,0.f,Carried);
    }
    Swap(Froth,NextFroth);
    AdvanceSwell(Dt);
}

// Steering and buoyancy share the same four columns. A dry neighbour
// contributes zero immersion, so the load tapers all the way to shore.
double FFlood::ImmersionDepth(V At,double Radius,V* Current) const
{
    if(Radius<=0.) {
        if(Current) *Current=V::ZeroVector;
        return 0.;
    }
    const FWetSection Water(*this,At,Radius,CellAt(At));
    if(Current) *Current=Water.Flow;
    return 2.*Radius*Water.Wet;
}

// The free swimmer's steering effort acts against the same columns
// that carried it. Exchange only the impulse needed to reach the
// commanded relative speed, even at a shallow edge or at giant mass.
void FFlood::Paddle(FCreature& Animal,double Radius,V Command,V Drive,float Dt)
{
    if(Dt<=0.f||Radius<=0.||Drive.IsNearlyZero()) return;
    const V At=Animal.Pos();
    const FWetSection Water(*this,At,Radius,CellAt(At));
    if(Water.Wet<=0.) return;
    const V Axis=Drive.GetSafeNormal2D();
    const V Arm=Water.Arm(*this,At,Radius);
    const V Site=At+Arm;
    const double RemainingSpeed=(Command-Animal.Body->GetPhysicsLinearVelocityAtPoint(Site))|Axis;
    if(RemainingSpeed<=0.) return;
    const double Both=Water.InverseMass+WaterInverseMass(Animal.Body,Site,Axis);
    const V Impulse=Axis*FMath::Min(Drive.Size2D()*Animal.Body->GetMass()*Dt,RemainingSpeed/Both);
    Water.React(*this,Impulse);
    Animal.Body->AddForceAtLocation(Impulse/Dt,Site);
    WaterMoment(Animal,Arm,Impulse);
}

float FFlood::Push(UPrimitiveComponent* C,float Density,float Dt,bool Timber,FCreature* Swimmer,FVector2f* CutDip)
{
    if(CutDip) *CutDip=FVector2f::ZeroVector;
    if(!C||Dt<=0.f) return 0.f;
    const int CentreCell=CellAt(C->Bounds.Origin);
    if(CentreCell<0) return 0.f;
    const FWaterHull Hull(C);
    const int Count=2*Hull.Ends+1;
    V Through=V::ZeroVector;
    double Lost=0.,Kg=0.,Coating=0.;
    for(int k=-Hull.Ends;k<=Hull.Ends;k++) {
        const V Sample=Hull.Section(k);
        const FWetSection Section(*this,Sample,Hull.Half,k?CellAt(Sample):CentreCell,Hull.Cap);
        const double Wet=Section.Wet;
        if(Wet<=0.) continue;
        if(Timber) Coating+=Wet;
        // A wet neighbour can support an otherwise dry centre. Let the
        // four-column overlap decide before querying the body instance.
        if(Kg==0.) {
            if(!C->IsSimulatingPhysics()) return 0.f;
            Kg=double(C->GetMass())/Count;
            if(Kg<=0.) return 0.f;
        }
        V Slip=Section.Flow-
            (Hull.Ends?C->GetPhysicsLinearVelocityAtPoint(Sample):C->GetPhysicsLinearVelocity());
        if(Timber&&Hull.Ends) Slip.Z+=Section.VerticalCurrent(*this,Sample.Z,Hull.Half);
        // A body can enter a settled pool without the player going in.
        // On this tick React receives the opposite impulse. On the next
        // tick the grid must transport it and part around the moving hull.
        if(Seconds>=SettleAfter&&Slip.SizeSquared()>=WakeSpeed*WakeSpeed)
            Runoff=FMath::Max(Runoff,1.f);
        const V FlatSlip=Flat(Slip);
        // A unit impulse changes the weighted fluid speed by the
        // sum of squared shares divided by the individual masses.
        const double ReducedKg=1./(1./Kg+Section.InverseMass);
        const double Damping=(Hull.Ends?4.:3.1)*Wet*FMath::Min(1.,1310./FMath::Max(1.,Slip.Size()));
        double Exchange=FMath::Min(ReducedKg,Kg*Damping*Dt);
        V PressureSlip=FlatSlip;
        if(Timber&&Hull.Ends) {
            // A station presents its curved side only to crossflow.
            // Flow parallel to a horizontal barrel meets its cut face.
            const V Cross=V::VectorPlaneProject(FlatSlip,Hull.Arm.GetSafeNormal());
            const double Side=4.*Hull.Radius*Hull.Radius;
            const double SweptKg=.5*.001*1.12*Side*Wet*Cross.Size()*Dt;
            Exchange=ReducedKg*SweptKg/(ReducedKg+SweptKg);
            PressureSlip=Flat(Cross);
            Through+=PressureSlip*Exchange;
            Lost+=PressureSlip.SizeSquared()*Exchange*(1.-.5*Exchange/ReducedKg);
        } else if(Swimmer&&2.*Hull.Half*Wet>2.&&FlatSlip.SizeSquared()>1.e-6) {
            // The body and the current can only reach a shared speed
            // once. Spend what is left after viscous drag on form drag.
            checkSlow(Swimmer->Body==C&&!Hull.Ends);
            const double Speed=FlatSlip.Size();
            const double Area=FMath::Min(1.,2.*Wet/1.65);
            const double Resistance=FMath::Min(2980.,.0083*Area*FlatSlip.SizeSquared());
            const double Added=FMath::Min(ReducedKg-Exchange,Kg*Dt*Resistance/Speed);
            Exchange+=Added;
            const double Effort=FMath::Min(1.,Added*Speed/(Kg*Dt*1290.));
            Swimmer->Load=FMath::Max(Swimmer->Load,float(.62*Effort));
        }
        const V Impulse=PressureSlip*Exchange;
        Section.React(*this,Impulse);
        const V Force=Up*((double(Gravity)/Density*Wet+Slip.Z*Damping)*Kg)+Impulse/Dt;
        if(Swimmer) {
            const V Arm=Section.Arm(*this,Sample,Hull.Half);
            WaterMoment(*Swimmer,Arm,Force*Dt);
            // Follow the line of action back to the upstream skin. The
            // core's change in speed already drives its recoil spring.
            if(Swimmer->Hide&&!Impulse.IsNearlyZero()) {
                const V Outward=-Dir(Impulse);
                const V Offset=V::VectorPlaneProject(Arm,Outward);
                const double Reach=FMath::Sqrt(FMath::Max(0.,Hull.Half*Hull.Half-Offset.SizeSquared()));
                const auto Facing=Swimmer->Hide->GetComponentQuat();
                const V Patch=Up+Facing.UnrotateVector(Offset+Outward*Reach)/Hull.Half;
                const double SpeedChange=Impulse.Size()/Kg;
                Swimmer->Tissue.Strike(Patch,Facing.UnrotateVector(Outward),FMath::Min(16.,SpeedChange/Swimmer->FreeRadius()));
            }
        }
        if(Hull.Ends) C->AddForceAtLocation(Force,Sample);
        else C->AddForce(Force/Kg,NAME_None,true);
    }
    if(!Timber) return 0.f;
    if(!Hull.Ends) return float(Coating);
    const V Span=Flat(Hull.Arm)*(Hull.Ends+.5);
    const double Beam=2.*Hull.Radius*Hull.Radius/Hull.Arm.Size();
    double AreaWeight=Count;
    // A cut may dip while its nearest station is still dry. Its own
    // columns provide the entering speed and absorb exactly the drag
    // delivered at the cut. Only the leading face meets that current.
    struct FCutFlow {V Impulse=V::ZeroVector;double Work=0.;};
    FCutFlow Ends[2];
    if(Hull.Cap>1.e-5&&!Span.IsNearlyZero()) {
        const double Projection=Hull.Arm.Size2D()/Hull.Arm.Size();
        const double CapWeight=.5*Hull.Cap/Hull.Arm.Size2D();
        AreaWeight+=2.*CapWeight;
        // One projection of disk area, two of normal speed. Cap is
        // the radius times the horizontal projection of the axis.
        const double Disk=UE_DOUBLE_PI*Hull.Cap*Hull.Cap*Projection;
        for(int j=0;j<2;++j) {
            const double Sign=j?1.:-1.;
            const V Point=Hull.Centre+Hull.Arm*((Hull.Ends+.5)*Sign);
            const FWetSection Face(*this,Point,Hull.Cap,CellAt(Point),Hull.Cap);
            // The cut disks account for one radius of side area in
            // total. A dipping end can be wet before its station is.
            Coating+=Face.Wet*CapWeight;
            if(CutDip) (*CutDip)[j]=float(Face.Wet);
            if(Face.Wet<=0.) continue;
            if(Kg==0.&&!C->IsSimulatingPhysics()) return 0.f;
            const V Out=Dir(Span)*Sign;
            const double Entry=(C->GetPhysicsLinearVelocityAtPoint(Point)-Face.Flow)|Out;
            if(Entry<=0.) continue;
            if(Seconds>=SettleAfter&&Entry>=WakeSpeed) Runoff=FMath::Max(Runoff,1.f);
            const double Inv=Face.InverseMass+WaterInverseMass(C,Point,Out);
            const double SweptKg=.5*.001*.82*Disk*Face.Wet*Entry*Dt;
            const double PushKg=SweptKg/(1.+SweptKg*Inv);
            Ends[j].Impulse=-Out*(Entry*PushKg);
            Ends[j].Work=Entry*Entry*PushKg*(1.-.5*PushKg*Inv);
            Face.React(*this,Ends[j].Impulse);
            C->AddForceAtLocation(Ends[j].Impulse/Dt,Point);
        }
    }
    // Both faces see the original incident water before any of the
    // lost work rolls into a pair of recirculating streams.
    PartCurrent(*this,Hull.Centre,Span,Beam,Through,Lost);
    for(const auto& End:Ends) PartCurrent(*this,Hull.Centre,Span,Beam,End.Impulse,End.Work);
    return float(Coating/AreaWeight);
}

static FIntPoint SurfaceSquare(const FFlood& Pool,V Point,int Cell)
{
    auto Lower=[](const FFlood::FMeshAxis& Axis,double Coordinate,int Lane) {
        const int Base=FMath::Clamp(Lane-(Coordinate<Channel.Position[Lane]),0,FFlood::N-2);
        const double Fraction=(Coordinate-Channel.Position[Base])/
            (Channel.Position[Base+1]-Channel.Position[Base]);
        return Axis.Sample[Base]+FMath::FloorToInt(Fraction*(Axis.Sample[Base+1]-Axis.Sample[Base]));
    };
    return FIntPoint(Lower(Pool.MeshX,Point.X,Cell%FFlood::N),Lower(Pool.MeshY,Point.Y,Cell/FFlood::N))-Pool.MeshBounds.Min;
}

// The depth solver stores one level per 91 cm cell. A tip can cross
// several much smaller triangles in that cell as the wave rolls back.
// Project onto the same displaced triangles, including their alternating
// diagonals. Use the solver directly outside the last wet mesh.
double FFlood::SurfaceZ(V LocalPoint,int Cell) const
{
    const double Level=Bed[Cell]+H[Cell];
    if(P.IsEmpty()||H[Cell]<.04f) return Level;
    const int Row=MeshBounds.Width();
    const auto Square=SurfaceSquare(*this,LocalPoint,Cell);
    auto Sample=[&](int a,int b,int c,double& Result) {
        if(!Colors[a].A||!Colors[b].A||!Colors[c].A) return false;
        const V AB=P[b]-P[a],AC=P[c]-P[a],AP=LocalPoint-P[a];
        const double Area=(AB^AC).Z;
        if(FMath::Abs(Area)<1.e-6) return false;
        const double U=(AP^AC).Z/Area,W=(AB^AP).Z/Area;
        if(U<-.00001||W<-.00001||U+W>1.00001) return false;
        Result=P[a].Z+U*AB.Z+W*AC.Z;
        return true;
    };
    // The drift is bounded by the shortest mesh interval. Try the
    // unshifted square first.
    for(const FIntPoint& Shift:{FIntPoint(0,0),FIntPoint(0,-1),FIntPoint(0,1),FIntPoint(-1,0),
        FIntPoint(1,0),FIntPoint(-1,-1),FIntPoint(-1,1),FIntPoint(1,-1),FIntPoint(1,1)}) {
        const int x=Square.X+Shift.X,y=Square.Y+Shift.Y;
        if(x<0||y<0||x+1>=Row||y+1>=MeshBounds.Height()) continue;
        const int a=y*Row+x,b=a+1,c=a+Row,d=c+1;
        double Height;
        if((x+y)%2 ? Sample(a,c,b,Height)||Sample(b,c,d,Height) :
                     Sample(a,c,d,Height)||Sample(a,d,b,Height)) return Height;
    }
    return Level;
}

// A current can carry the player far from the original rupture.
// Anchor the road reflection to the same resolved grid as the
// moving surface. Keep the existing outlet patch near a source.
V FFlood::RoadOffset(V Body,double Radius) const
{
    const int Under=CellAt(Body);
    if(!Sheet||Under<0||H[Under]<VisibleWaterDepth||Body.Z-Radius*1.34>Bed[Under]+H[Under])
        return V::ZeroVector;
    const V Focus(MeshX.Focus,MeshY.Focus,0.);
    return Focus*(Width*FMath::SmoothStep(1.,3.,Focus.GetAbsMax()));
}

void FStreet::DrawFloods()
{
    const FFlood* Nearest=nullptr;
    double Distance=FMath::Square(2500.);
    bool Changed=false;
    V Patch=V::ZeroVector;
    for(auto& Flood:Bursts) {
        if(Flood.SurfaceDirty) Flood.Draw(*this);
        const V Offset=Player.Body?Flood.RoadOffset(Player.Pos(),Player.Radius()):V::ZeroVector;
        const double Range=V::DistSquared(Camera,Flood.Origin+Offset);
        if(Flood.Sheet&&Range<Distance) {
            Nearest=&Flood;
            Patch=Offset;
            Distance=Range;
            Changed=Flood.SurfaceDirty;
        }
        Flood.SurfaceDirty=false;
    }
    Skin* Sheet=Nearest?Nearest->Sheet:nullptr;
    if(!FApp::CanEverRender()||(!Changed&&ReflectedSheet==Sheet)) return;

    // Project the highest resolution patch of the nearest spill onto
    // the opaque road. Its reflection is visible through the clear sheet.
    constexpr int Side=6*Divisions+1;
    {
        FLinearColor Window=FLinearColor::Transparent;
        if(Nearest) {
            if(!StreetRipple) {
                StreetRipple=UTexture2D::CreateTransient(Side,Side,PF_B8G8R8A8);
                Pawn->Assets.Add(StreetRipple);
                StreetRipple->SRGB=false;
                StreetRipple->NeverStream=true;
                StreetRipple->Filter=TF_Bilinear;
                StreetRipple->UpdateResource();
            }
            const V Spot=Nearest->Origin+Patch;
            Window=FLinearColor(Spot.X,Spot.Y,1.f/(Side*PitchCm),0);
        }
        for(Mat* M:RoadFilms()) {
            M->SetVectorParameterValue(TEXT("WaterWindow"),Window);
            if(ReflectedSheet!=Sheet) M->SetTextureParameterValue(TEXT("WaterSlope"),StreetRipple);
        }
        ReflectedSheet=Sheet;
    }
    if(!Nearest) return;
    auto* Pixels=new FColor[Side*Side];
    const FIntRect& Bounds=Nearest->MeshBounds;
    // The outlet grid has constant pitch. Elsewhere the subdivisions
    // change with distance. Interpolate the actual sheet coordinates
    // onto the same world-aligned texels instead of moving a decal.
    struct FSpan {int At=-1,Next=0;double T=0.;};
    FSpan X[Side],Y[Side];
    auto Locate=[](FSpan* Out,const FFlood::FMeshAxis& Axis,int First,int Last,double Offset) {
        int k=First;
        for(int p=0;p<Side;p++) {
            const double Position=Offset+(p-Side/2)*double(PitchCm);
            while(k<Last&&Axis.Detail[k].Position<Position-.001) ++k;
            if(k>=Last) break;
            const double High=Axis.Detail[k].Position;
            if(FMath::Abs(Position-High)<.001) Out[p]={k-First,k-First,0.};
            else if(k>First) {
                const double Low=Axis.Detail[k-1].Position;
                Out[p]={k-First-1,k-First,(Position-Low)/(High-Low)};
            }
        }
    };
    Locate(X,Nearest->MeshX,Bounds.Min.X,Bounds.Max.X,Patch.X);
    Locate(Y,Nearest->MeshY,Bounds.Min.Y,Bounds.Max.Y,Patch.Y);
    auto Sample=[&](int x,int y) {
        const int i=y*Bounds.Width()+x;
        const V& Normal=Nearest->Normals[i];
        return FVector4(Normal.X,Normal.Y,Nearest->Pigment[i].Y,1.)*double(Nearest->Colors[i].A);
    };
    auto Encode=[](double Slope) {return uint8(FMath::Clamp(FMath::RoundToInt(Slope*(127./.65))+128,1,255));};
    for(int y=0;y<Side;y++) for(int x=0;x<Side;x++) {
        FColor& Pixel=Pixels[y*Side+x];
        const FSpan A=X[x],B=Y[y];
        if(A.At<0||B.At<0) {Pixel=FColor(128,128,0,0);continue;}
        auto Row=[&](int j) {
            const auto Low=Sample(A.At,j);
            return A.At==A.Next?Low:FMath::Lerp(Low,Sample(A.Next,j),A.T);
        };
        const auto Low=Row(B.At);
        const auto Value=B.At==B.Next?Low:FMath::Lerp(Low,Row(B.Next),B.T);
        if(Value.W<.5) {Pixel=FColor(128,128,0,0);continue;}
        Pixel=FColor(Encode(Value.X/Value.W),Encode(Value.Y/Value.W),
            uint8(FMath::Clamp(Value.Z/Value.W,0.,1.)*255.),uint8(FMath::RoundToInt(Value.W)));
    }
    static const FUpdateTextureRegion2D Region(0,0,0,0,Side,Side);
    StreetRipple->UpdateTextureRegions(0,1,&Region,Side*sizeof(FColor),sizeof(FColor),reinterpret_cast<uint8*>(Pixels),
        [](uint8* Bytes,const FUpdateTextureRegion2D*) {delete[] reinterpret_cast<FColor*>(Bytes);});
}

// Bubbles arriving beneath the shutter cannot climb the next wall
// without enough velocity head. Use the same limit for fresh entries.
static float FoamReach(const FFlood& Pool,int k,float Level)
{
    const float Above=Level-(Pool.Bed[k]+Pool.H[k])-FFlood::Width;
    if(Above<=0.f) return 1.f;
    const float Head=(Pool.Qx[k]*Pool.Qx[k]+Pool.Qy[k]*Pool.Qy[k])/(2.f*Pool.Gravity*Pool.H[k]*Pool.H[k]);
    return Above>=Head?0.f:1.f-FMath::SmoothStep(0.f,Head,Above);
}

// The freshly resolved triangles can already be above the tip. Show
// its air on those triangles now. CatchCrests still owns all transfers
// at the next water step, so repeated draws cannot add an impulse.
void FFlood::PrintCrests(bool Breached)
{
    if(Froth.Num()!=Cells||(Breakers.IsEmpty()&&FallingFilm.IsEmpty()&&SurfacePrints.IsEmpty())) return;
    struct FStrip {const FBreaker* Lip;V Centre;float Credit,PrintSpeed;double Elapsed;};
    TMap<int,FStrip,TInlineSetAllocator<8>> Strips;
    // The projected dose already took part in the liquid pass.
    // Only its local redistribution and the aerated cap remain.
    for(auto& Lip:Breakers) if(Lip.PendingDepth>0.f) {
        V Tip;
        const int i=CoveredTip(Lip,Tip);
        if(i<0) continue;
        const auto Hit=CrestEntry(*this,Lip,Tip,i,Lip.FallDt);
        const int Seat=Hit.IsSet()?Hit->Seat:i;
        const float Gain=Lip.ReturnedAir(Seat)-Froth[Seat];
        if(Gain<=0.f) continue;
        if(Hit.IsSet()&&!Hit->Bank) {
            const auto* Existing=Strips.Find(Seat);
            if(!Existing||Existing->Credit<Gain) {
                const auto Press=EntryPress(Lip,*Hit,Gravity);
                Strips.Add(Seat,FStrip{&Lip,Hit->Entry,Gain,float(Press.Rate*Press.Lift),Hit->Age});
            }
        }
    }
    // A one-cell dose is a tent centred on a solver knot. Re-form only
    // its contribution into a ridge at the actual entry. When the pool
    // overtakes the tail the bubbles keep moving but can no longer rise.
    auto Gather=[&](const FBreaker& Lip,double Elapsed) {
        const float Active=Lip.PrintShare();
        if(Active<=0.f) return;
        const V Centre(Lip.PrintAt.X,Lip.PrintAt.Y,0.);
        const int Seat=CellAt(Origin+Centre);
        if(RunoutFraction(Seat)<=0.f||Froth[Seat]<=0.f) return;
        auto* Existing=Strips.Find(Seat);
        const float Credit=FMath::Min(Froth[Seat],Lip.PrintAir)*Active;
        if(!Existing) {
            Strips.Add(Seat,FStrip{&Lip,Centre,Credit,Lip.PrintSpeed,Elapsed});
            return;
        }
        const auto& Prior=*Existing->Lip;
        if(Prior.ReturnedAt<=0.f) return;
        // Only one footprint can shape a knot. Keep the larger surviving
        // share when streaks converge, without pooling older claims.
        if(Lip.Age!=Lip.ReturnedAt) {
            if(Credit>Existing->Credit) *Existing=FStrip{&Lip,Centre,Credit,Lip.PrintSpeed,Elapsed};
            return;
        }
        Existing->Credit=FMath::Min(Froth[Seat],Existing->Credit+Lip.PrintAir*Active);
        if(Lip.PrintAir>Prior.PrintAir||(Lip.PrintAir==Prior.PrintAir&&Elapsed>Existing->Elapsed))
            *Existing=FStrip{&Lip,Centre,Existing->Credit,Lip.PrintSpeed,Elapsed};
    };
    // Combine the first returns sharing a new dose before comparing
    // them with older marks. Pending impacts keep their own footprint.
    for(bool Fresh:{true,false}) {
        for(const auto& Lip:FallingFilm) if((Lip.Age==Lip.ReturnedAt)==Fresh) Gather(Lip,Lip.Age-Lip.ReturnedAt+Lip.FirstWet);
        for(const auto& Lip:SurfacePrints) if((Lip.Age==Lip.ReturnedAt)==Fresh) Gather(Lip,0.);
    }
    if(Strips.IsEmpty()) return;
    // Adjacent marks share vertices. Apply the older splash first
    // even as it moves between Breakers, FallingFilm and SurfacePrints.
    // Sort pointers after gathering to leave the map in place.
    using FStamp=TPair<int,FStrip>;
    TArray<const FStamp*,TInlineAllocator<3*BreakerLimit>> Order;
    for(const auto& Entry:Strips) Order.Add(&Entry);
    if(Order.Num()>1) Order.Sort([](const FStamp& A,const FStamp& B) {
        auto SinceTouch=[](const FStrip& S) {
            const auto& Lip=*S.Lip;
            // A pending hit records the substep that becomes FirstWet.
            // Elapsed alone goes to zero when the lift ends.
            return Lip.ReturnedAt>0.f?Lip.Age-Lip.ReturnedAt+Lip.FirstWet:float(S.Elapsed);
        };
        const float OldA=SinceTouch(A.Value),OldB=SinceTouch(B.Value);
        if(OldA!=OldB) return OldA>OldB;
        const V& P0=A.Value.Lip->Foot;
        const V& P1=B.Value.Lip->Foot;
        if(P0.X!=P1.X) return P0.X<P1.X;
        if(P0.Y!=P1.Y) return P0.Y<P1.Y;
        return A.Key<B.Key;
    });
    struct FDebit {int Slot;double Change,Area;};
    TArray<FDebit,TInlineAllocator<128>> Moves;
    TMap<int,float,TInlineSetAllocator<128>> Caps;
    for(const FStamp* Entry:Order) {
        const auto& [Seat,Patch]=*Entry;
        const int a=Seat%N,b=Seat/N;
        if(a<=0||b<=0||a>=N-1||b>=N-1) continue;
        const auto& Lip=*Patch.Lip;
        const V Run=Dir(Lip.Flow+Lip.Throw),Side=Up^Run;
        const auto& X=MeshX.Detail;
        const auto& Y=MeshY.Detail;
        const int Left=MeshX.Sample[a-1],Right=MeshX.Sample[a+1];
        const int Bottom=MeshY.Sample[b-1],Top=MeshY.Sample[b+1];
        if(Left<MeshBounds.Min.X||Right>=MeshBounds.Max.X||Bottom<MeshBounds.Min.Y||Top>=MeshBounds.Max.Y) continue;
        // Only part of a moving return may have crossed this face.
        // Narrow the tent to that share of the entrained air before
        // balancing the sampled areas. Spreading a partial dose over
        // the whole cell makes the crest blink at each crossing.
        const double Density=Lip.ReturnedAir(Seat)*Lip.PrintSurvival;
        if(Density<=0.||Patch.Credit<=0.) continue;
        const double Span=WaterCellArea(Seat)/(2.*Lip.HalfWidth);
        const double Footprint=Span*FMath::Min(1.,Patch.Credit/Density);
        // A tent with fewer than two samples per flank changes
        // brightness as the fine grid follows the player. Blend its
        // variance with that of the source cell when unresolved.
        const double MeanPitch=FMath::Abs(Run.X)*(X[Right].Position-X[Left].Position)/(Right-Left)+
            FMath::Abs(Run.Y)*(Y[Top].Position-Y[Bottom].Position)/(Top-Bottom);
        const double Unresolved=1.-FMath::SmoothStep(1.,2.,Footprint/MeanPitch);
        const double Filtered=FMath::Sqrt(FMath::Lerp(Footprint*Footprint,Span*Span,.5*Unresolved));
        const double Peak=255.*Density;
        // Return the entrained air up the face of the arriving sheet.
        // A parcel cannot rise by more than its incident head or the
        // depth of the water feeding it. Reuse its impact time even
        // when the first contact was between two solver samples.
        const double Into=EntrySpeed(Lip,Gravity,Lip.Age-Patch.Elapsed);
        const double RiseSpeed=FMath::Min(Into,FMath::Sqrt(2.*Gravity*Lip.FeedDepth));
        // Only the water swept down by the combined column can carry
        // new bubbles. Bound the depth of the aerated layer by that
        // stroke, keeping the flight time of the incident head.
        const double Rise=FMath::Max(.0,RiseSpeed-.5*Gravity*Patch.Elapsed);
        const double Height=Patch.Credit*Patch.Elapsed*FMath::Min(Rise,double(Patch.PrintSpeed));
        // Only a separating crest has a sampled inlet and shared run.
        // Freeze its footprint at first touch even after its cap subsides.
        FVector2D Rim[FBreaker::Bands];
        const bool Bank=Lip.SupplyLine.IsSet()&&Lip.Life>0.f;
        if(Bank) Lip.EntryRim(Lip.ReturnedAt>0.f?Lip.ReturnedAt-Lip.FirstWet:Lip.Age-Patch.Elapsed,Rim);
        Moves.Reset();
        double Give=0.,Take=0.;
        for(int y=Bottom+1;y<Top;++y) for(int x=Left+1;x<Right;++x) {
            const int i=(y-MeshBounds.Min.Y)*MeshBounds.Width()+x-MeshBounds.Min.X;
            const auto& Ink=Colors[i];
            if(Ink.A!=255||Ink.R==255) continue;
            const int k=X[x].Cell+N*Y[y].Cell;
            if(RunoutFraction(k)<=0.f||RunoutFraction(k+1)<=0.f||
                RunoutFraction(k+N)<=0.f||RunoutFraction(k+N+1)<=0.f) continue;
            if(Breached&&Gravity>0.f&&FMath::Max(FMath::Abs(X[x].Position),FMath::Abs(Y[y].Position))<8.f*Width&&
                FoamReach(*this,Seat,float(P[i].Z))<1.f) continue;
            const V D=V(X[x].Position,Y[y].Position,0.)-Patch.Centre;
            const double Across=D|Side;
            // The old bilinear mark reaches all four neighbouring quads.
            // Recover only its paid share there, including outside the moving
            // strip. The new crest and its lift still end on the two rims.
            const bool InsideWing=FMath::Abs(Across)<=Lip.HalfWidth;
            if(!InsideWing&&!Ink.R) continue;
            const double Wing=InsideWing?FMath::Lerp(1.,double(Lip.Inlet[Across>0.?1:0].Head),FMath::Abs(Across)/Lip.HalfWidth):0.;
            // Round just the apex within a mesh interval. The cubic
            // joins the linear flank at unit slope. Rounding the whole
            // ridge lets the older grid peak outweigh the moving lip.
            const double AlongFront=D|Run;
            const double Gap=FMath::Abs(AlongFront);
            const double Pitch=.5*(FMath::Abs(Run.X)*(X[x+1].Position-X[x-1].Position)+
                                    FMath::Abs(Run.Y)*(Y[y+1].Position-Y[y-1].Position));
            const double Length=FMath::Max(Pitch,Filtered);
            auto Profile=[&](double Reach) {
                const double Along=FMath::Min(1.,Gap/FMath::Min(Pitch,Reach));
                return Wing*FMath::Max(0.,1.-Gap*Along*(2.-Along)/Reach);
            };
            // Centre the entrained air on the moving strip. A parabola of
            // half-width 3L/4 integrates to L and has one distinct peak.
            // Match the flank of the falling film before balancing air.
            double Line=AlongFront;
            if(Bank&&InsideWing) {
                int j=Across<0.?1:FBreaker::Bands/2+1;
                while(j<FBreaker::Bands-1&&Rim[j].X<Across) ++j;
                const auto& A=Rim[j-1];const auto& B=Rim[j];
                if(B.X>A.X) Line-=FMath::Lerp(A.Y,B.Y,FMath::Clamp((Across-A.X)/(B.X-A.X),.0,1.));
            }
            const double Wet=FMath::Max(0.,1.-FMath::Square(Line/(.75*Length)));
            const double Head=FMath::Lerp(1.,double(Lip.Inlet[Across>0.?1:0].Head),
                FMath::SmoothStep(0.,1.,FMath::Abs(Across)/Lip.HalfWidth));
            const double Want=InsideWing?FMath::FloorToDouble(Peak*Head*Wet):0.;
            // The incident front sets the extent of the rise. The
            // remaining dose has already set its height.
            if(InsideWing&&Height>0.&&Gap<Span) {
                // Use the crest's own flank and transverse ribs. The
                // two edges taper to zero before the next sheet.
                const double Rib=Across/Lip.HalfWidth;
                const double Envelope=FMath::Square(1.-Rib*Rib)*(.8+.2*FMath::Cos(9.*Rib+Lip.Phase));
                const float Cap=float(Height*Envelope*FMath::Square(Profile(Span)));
                auto& Over=Caps.FindOrAdd(i,0.f);
                Over=FMath::Max(Over,Cap);
            }
            const double Air=Patch.Credit*(X[x].Cell==a?1.-X[x].Fraction:X[x].Fraction)*
                (Y[y].Cell==b?1.-Y[y].Fraction:Y[y].Fraction);
            // Undo only the credited part of the coverage union. Existing
            // foam and the portion due to breaking geometry stay in place.
            const double Debit=FMath::Min(double(Ink.R),(255.-Ink.R)*Air/(1.-Air));
            const double Change=FMath::Max(-Debit,Want-Ink.R);
            if(Change==0.) continue;
            // Each alternating diagonal is shared by the even vertex.
            const double Area=(X[x+1].Position-X[x-1].Position)*(Y[y+1].Position-Y[y-1].Position)*((x+y)%2?1.:2.);
            Moves.Add({i,Change,Area});
            if(Change>0.) Take+=Area*Change; else Give-=Area*Change;
        }
        if(Take<=0.||Give<=0.) continue;
        double Balance=0.;
        for(const auto& Move:Moves) {
            const double Delta=Move.Change*FMath::Min(Give,Take)/(Move.Change>0.?Take:Give);
            const int R=Colors[Move.Slot].R;
            const int Delivered=FMath::Clamp(FMath::RoundToInt(Delta+Balance/Move.Area),
                FMath::FloorToInt(Delta),FMath::CeilToInt(Delta));
            Colors[Move.Slot].R=uint8(R+Delivered);
            Balance+=(Delta-Delivered)*Move.Area;
        }
    }
    // Merge overlapping caps before unrolling the surface and computing
    // normals. The gas layer displaces no additional liquid in the grid.
    for(const auto& [Index,Cap]:Caps) P[Index].Z+=Cap;
}

void FFlood::Draw(FStreet& S)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Flood_Draw);
    const double Begin=FPlatformTime::Seconds();
    const bool First=!Sheet;
    // The solver still covers the entire street. Submit just the wet
    // rectangle and its first dry neighbours, so the slope and the last
    // submerged triangle agree with those on the full grid.
    int Left=N/2,Right=N/2,Bottom=N/2,Top=N/2;
    float Deepest=0.f;
    for(int k=0;k<Cells;++k) if(H[k]>=VisibleWaterDepth) {
        Deepest=FMath::Max(Deepest,H[k]);
        Left=FMath::Min(Left,k%N);Right=FMath::Max(Right,k%N);
        Bottom=FMath::Min(Bottom,k/N);Top=FMath::Max(Top,k/N);
    }
    // Grow in strips. Receding waves can reuse the index buffer.
    const V Feet=S.Player.Body&&CellAt(S.Player.Pos())>=0?S.Player.Pos()-Origin:V::ZeroVector;
    const bool Breached=!Aperture.IsEmpty()&&Origin.Equals(FStreet::Waterworks(),1.);
    MeshX.Resolve(Feet.X,this,1,Breached);
    MeshY.Resolve(Feet.Y,this,N,Breached);
    if(S.SurgeRun&&!S.ProfileRun&&Seconds<3.6&&FParse::Param(FCommandLine::Get(),TEXT("WaterSight"))) {
        FString Spans;
        for(int i=N/2+12;i<N/2+25;i++) Spans+=FString::Printf(TEXT(" %d"),MeshX.Sample[i+1]-MeshX.Sample[i]);
        UE_LOG(LogTemp,Display,TEXT("Water sampling %d focus %d pressure %d spans%s"),
            S.Frame-48,MeshX.Focus,int(MeshX.PressureFit),*Spans);
    }
    auto Start=[](const FMeshAxis& Axis,int Cell) {return Axis.Sample[FMath::Max(0,Cell-1)]/24*24;};
    auto End=[](const FMeshAxis& Axis,int Cell) {
        const int Last=Axis.Sample[FMath::Min(N-1,Cell+1)];
        return FMath::Min((Last/24+1)*24,Axis.Detail.Num());
    };
    FIntRect Bounds(Start(MeshX,Left),Start(MeshY,Bottom),End(MeshX,Right),End(MeshY,Top));
    if(!First) Bounds.Union(MeshBounds);
    const bool Resize=First||MeshBounds!=Bounds;
    MeshBounds=Bounds;
    const int Row=MeshBounds.Width(),Count=Row*MeshBounds.Height();
    TArray<int32> Faces;
    if(First) {
        Sheet=S.Component<Skin>();
        Sheet->SetCastShadow(false);
        Sheet->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        auto* Water=Mat::Create(S.Asset<UMaterialInterface>(TEXT("/Game/Street/SheetWater")),S.Pawn);
        Water->SetVectorParameterValue(TEXT("Absorption"),FLinearColor(.012f,.106f,.117f));
        Water->SetVectorParameterValue(TEXT("Waves"),FLinearColor(.44f,.44f,1));
        Water->SetVectorParameterValue(TEXT("Sky"),FLinearColor(.154f,.19f,.203f));
        Water->SetScalarParameterValue(TEXT("Bubble"),1.13f);
        Water->SetVectorParameterValue(TEXT("Foam"),FLinearColor(.62f,.76f,.79f));
        Water->SetVectorParameterValue(TEXT("Skylight"),FLinearColor(.002f,.003f,.0035f));
        Water->SetScalarParameterValue(TEXT("Opacity"),.26f);
        Water->SetScalarParameterValue(TEXT("Rough"),.098f);
        Water->SetScalarParameterValue(TEXT("Capillary"),.26f);
        Sheet->SetMaterial(0,Water);
        // A sparse airborne sheet must not replace the reflection
        // depth of the pool underneath it, even at near-zero coverage.
        auto* SprayFilm=Mat::Create(S.Asset<UMaterialInterface>(TEXT("/Game/Street/SpraySheet")),Sheet);
        SprayFilm->CopyParameterOverrides(Water);
        SprayFilm->SetScalarParameterValue(TEXT("WaterColumn"),0.f);
        SprayFilm->SetScalarParameterValue(TEXT("Atomised"),.81f);
        SprayFilm->SetScalarParameterValue(TEXT("Opacity"),.57f);
        SprayFilm->SetVectorParameterValue(TEXT("Scatter"),FLinearColor(.033f,.045f,.058f));
        Sheet->SetMaterial(2,SprayFilm);
        Water->SetScalarParameterValue(TEXT("CarryFoam"),1.f);
        Sheet->SetWorldLocation(Origin);
    }
    if(Resize) {
        P.SetNum(Count);Normals.SetNum(Count);Colors.SetNum(Count);UV.SetNum(Count);Pigment.SetNum(Count);FoamTravel.SetNum(Count);
    }
    // Bucket impulse footprints before running the fine surface pass.
    // Include advection and the whole ejected lip. Keep insertion order so
    // overlapping rings sum exactly as they did in the solver.
    constexpr int Tile=8;
    const int Across=(Row+Tile-1)/Tile;
    struct FTrack {
        V Centre,Along,Side;
        double Shear,Pressure,Turn,Aeration,HeightScale,WaveNumber,Even,Odd;
        double Orbit,InverseLimit,FilmOrbit;
    };
    TArray<FTrack> Tracks;
    Tracks.Reserve(Bows.Num());
    struct FSpan {int Id;uint32 Mask;};
    struct FPatch {
        uint32 Returns=0;
        TArray<int,TInlineAllocator<8>> Impacts;
        TArray<int,TInlineAllocator<4>> Hulls;
        TArray<FSpan,TInlineAllocator<8>> Wakes;
    };
    TArray<FPatch> Patches;
    Patches.SetNum(Across*((MeshBounds.Height()+Tile-1)/Tile));
    auto Index=[](const FMeshAxis& Axis,double X,int Min,int Size) {
        const int Upper=Algo::LowerBoundBy(Axis.Detail,float(X),&FMeshAxis::FPoint::Position);
        return FMath::Clamp(Upper-Min,0,Size-1);
    };
    auto VertexX=[&](double X) {return Index(MeshX,X,MeshBounds.Min.X,Row);};
    auto VertexY=[&](double Y) {return Index(MeshY,Y,MeshBounds.Min.Y,MeshBounds.Height());};
    auto BinX=[&](double X) {return VertexX(X)/Tile;};
    auto BinY=[&](double Y) {return VertexY(Y)/Tile;};
    for(int k=0;k<DropWaves.Num();++k) {
        const auto& Drop=DropWaves[k];
        const double Outer=Drop.Radius+Drop.Speed*Drop.Age+.28*PitchCm+.1;
        const int Low=BinX(Drop.Point.X-Outer),High=BinX(Drop.Point.X+Outer);
        const int FirstBin=BinY(Drop.Point.Y-Outer),LastBin=BinY(Drop.Point.Y+Outer);
        for(int y=FirstBin;y<=LastBin;++y) for(int x=Low;x<=High;++x)
            Patches[y*Across+x].Returns|=1u<<k;
    }
    constexpr double ReturnK=.153; // radians/cm of the returning wave
    struct FRingBand {
        FRing::FLoadedLip Load;
        V Root;
        double Near2=0.,Far2=0.,Group=0.,PhaseSlip=0.,Inward=0.;
    };
    TArray<FRingBand,TInlineAllocator<40>> ContactLoads;
    for(int k=0;k<Rings.Num();k++) {
        const auto& Ring=Rings[k];
        auto& Band=ContactLoads.AddDefaulted_GetRef();
        Band.Load=Ring.Entrain(Ring.Age,Gravity);
        const V RootSite=Ring.Point-Band.Load.Lag;
        Band.Root=RootSite;
        double Outer=7.+Ring.Speed*Ring.Age+Ring.Radius+81.;
        if(Ring.Ejection>0.f) {
            const double Lip=.29*Ring.Ejection+.34*Ring.Speed;
            const double Lift=Ring.Ejection/Gravity;
            Band.Group=Ring.Speed;
            // Keep the pressure speed through takeoff. Once a moving
            // solid's sheet returns, its energy travels at d(omega)/dk
            // and its crests at omega/k, omega^2 = g k tanh(k h).
            // LiftRim stores sqrt(g h) for the loaded strip.
            if(!Ring.Upstream.IsZero()&&Ring.Speed>0.f) {
                const double KH=ReturnK*FMath::Square(double(Ring.Speed))/Gravity;
                const auto Wave=WaveMotion(Gravity,ReturnK,KH);
                Band.Group=Wave.Group;
                Band.PhaseSlip=Wave.Slip;
                Band.Inward=Wave.Group+Wave.Slip/ReturnK;
            }
            const double Wide=Ring.OuterSeat();
            double Far=41.+Band.Load.Reach+1.28*(Wide+Lip*Ring.Age)+Band.Group*Ring.Age;
            // FRing::Lip bounds the ridge at 2.08 and drive at 1.08.
            // Thus its last arrival is before 2.5 lifts and its widest
            // footprint below 1.29. The measured solid's returning
            // crest contracts inside this radius faster than its group.
            const double Last=2.5*Lift;
            if(Ring.Age>1.14*Last) {
                const double Mean=(Ring.Radius+Lip*1.41*Lift)*.88;
                const double Travel=double(Ring.Age)*Band.Group;
                double Inner=Mean,Upper=Mean;
                if(!Ring.Upstream.IsZero()||Ring.Age<Last+.32) {
                    // A later landing shortens propagation by exactly
                    // the flight time. Bound their sum over [0,Last].
                    Inner=0.;
                    Upper=FMath::Max(Mean,1.29*Wide+Band.Load.Reach+
                        Last*FMath::Max(.0,1.29*Lip-Band.Group));
                }
                Far=FMath::Min(Far,Travel+Upper+41.1);
                if(Ring.BeamAspect==1.||Band.Inward*(Ring.Age-Last)>.919*(Wide+Lip*Last))
                    Band.Near2=FMath::Square(FMath::Max(.0,Travel+Inner-Last*Band.Group-73.1));
            }
            Band.Far2=FMath::Square(Far);
            Outer=7.+Far;
        }
        const int LeftBin=BinX(RootSite.X-Outer),RightBin=BinX(RootSite.X+Outer);
        const int StartBin=BinY(RootSite.Y-Outer),EndBin=BinY(RootSite.Y+Outer);
        for(int y=StartBin;y<=EndBin;++y) for(int x=LeftBin;x<=RightBin;++x)
            Patches[y*Across+x].Impacts.Add(k);
    }
    // A group of neighbouring wake sources usually spans just a few
    // pressure cells. Their vorticity stays fixed throughout this draw.
    TArray<double> SpinCache;
    if(!Bows.IsEmpty()) SpinCache.Init(DBL_MAX,Cells);
    auto Spin=[&](int j) {
        double& Cached=SpinCache[j];
        if(Cached==DBL_MAX) Cached=WaterSpin(*this,j);
        return Cached;
    };
    const FBow* WaterBows=Bows.GetData();
    auto IndexWake=[&](int k) {
        const auto& Bow=WaterBows[k];
        if(Bow.Age>0.) {
            // The centre already follows the local current. Widen
            // the crest as it disperses, with a matching loss in height.
            const double R=Bow.Radius,Spread=FMath::Sqrt(Gravity*R/PI);
            const double Span=Bow.Age*Spread,Elapsed=Bow.Age*WakeClock(Spread,R);
            const double StartWidth=WakeWidth(R);
            const double Sigma=.47*R+.18*Span+PitchCm;
            const V Side=Bow.Axis,Along=Side^Up;
            const int Cell=CellAt(Origin+Bow.Point);
            if(Cell<0||H[Cell]<2.f) return;
            const auto [Base,DX,DY,U,W]=FWaterQuad(Cell,Bow.Point);
            const double Rate=FMath::Lerp(FMath::Lerp(Spin(Base),Spin(Base+1),U),
                FMath::Lerp(Spin(Base+N),Spin(Base+N+1),U),W);
            const double Turn=FMath::Clamp(.5*Bow.Age*Rate,-1.,1.);
            const double Pressure=Bow.Pressure*R/Sigma*(1.-FMath::SmoothStep(.72,1.04,Elapsed));
            const double Aeration=FMath::SmoothStep(.04,.31,Bow.Age);
            // The transported pressure already includes the energy loss
            // and the widening footprint. Air density follows both.
            // A gravity wave carries energy proportional to height squared times
            // width, so only their square root attenuates its elevation.
            const double EnergyFraction=FMath::Exp(-WakeEnergyLoss*Elapsed)*StartWidth/Sigma;
            const double HeightScale=1./FMath::Sqrt(EnergyFraction);
            // Across the wake the profile is exp(-x*x)*(1-2*x*x).
            // Its crest curvature is -6/Sigma^2 at unit height. Match
            // that curvature with the local cosine used for tread waves.
            // Both Gaussian profiles integrate to zero. With the sqrt(3)
            // factor the odd profile x has the same squared integral
            // as 1-2x^2, so phase alone cannot add water or energy.
            double Sine,Cosine;
            FMath::SinCos(&Sine,&Cosine,Bow.Phase);
            // A free crest carries surface water at g * elevation / phase
            // speed. The stored direction already contains 1/Sigma.
            const double K=PI/R;
            const auto Wave=WaveMotion(Gravity,K,K*H[Cell]);
            const double Celerity=Wave.Group+Wave.Slip/K;
            // The opposed odd profiles coincide on entry. Their displacement
            // cancels there. Translation and phase slip both contribute to
            // its first derivative, which must equal the orbital speed.
            const double ReleaseOrbit=Celerity>0.?Sigma*Gravity/Celerity:0.;
            const double ReleaseRate=Wave.Group/Sigma+Wave.Slip/FMath::Sqrt(3.);
            // Shear about the centre, reaching the existing .16 R bound
            // at the two ends of the supported strip. An opposed packet
            // reverses both axes, so its odd profile cancels on entry.
            const int Id=Tracks.Add({Bow.Point,Along/(1.24*R),Side/Sigma,.16*R/(2.3*Sigma),
                Pressure,Turn,Aeration,HeightScale,FMath::Sqrt(6.)/Sigma,Cosine,Sine*FMath::Sqrt(3.),
                ReleaseOrbit,1./FMath::Min(SlopeLimit/K,DraftLimit*H[Cell]),ReleaseRate>0.?ReleaseOrbit/ReleaseRate:0.});
            const V Extent=Along.GetAbs()*(2.3*1.24*R)+
                Side.GetAbs()*(.16*R+2.4*Sigma)+V(.28*PitchCm+.1);
            // Clip each tile to the exact vertex rectangle already
            // expanded for the maximum horizontal drift and shear.
            // Bits 0..7 cover columns, 8..15 cover rows in the tile.
            const int X0=VertexX(Bow.Point.X-Extent.X),X1=VertexX(Bow.Point.X+Extent.X);
            const int Y0=VertexY(Bow.Point.Y-Extent.Y),Y1=VertexY(Bow.Point.Y+Extent.Y);
            auto LaneMask=[](int A,int B,int Bin) {
                const int StartBit=FMath::Max(0,A-Bin*Tile),EndBit=FMath::Min(Tile,B+1-Bin*Tile);
                return (1u<<EndBit)-(1u<<StartBit);
            };
            for(int y=Y0/Tile;y<=Y1/Tile;++y) for(int x=X0/Tile;x<=X1/Tile;++x)
                Patches[y*Across+x].Wakes.Add({Id,LaneMask(X0,X1,x)|(LaneMask(Y0,Y1,y)<<Tile)});
            return;
        }
        const V From=Bow.Point-Bow.Axis*Bow.Radius*3.6;
        const double Margin=Bow.Radius*2.39;
        const int X0=BinX(FMath::Min(From.X,Bow.Point.X)-Margin),X1=BinX(FMath::Max(From.X,Bow.Point.X)+Margin);
        const int Y0=BinY(FMath::Min(From.Y,Bow.Point.Y)-Margin),Y1=BinY(FMath::Max(From.Y,Bow.Point.Y)+Margin);
        for(int y=Y0;y<=Y1;++y) for(int x=X0;x<=X1;++x)
            Patches[y*Across+x].Hulls.Add(k);
    };
    for(int k=0;k<Bows.Num();++k) IndexWake(k);
    const double Indexed=S.SurgeRun&&!S.ProfileRun?FPlatformTime::Seconds():.0;
    if(S.SurgeRun&&S.Frame%6==0&&Tracks.Num()) {
        double MaxTurn=0.,Sum=0.;
        for(const auto& Track:Tracks) {
            const double Turn=FMath::Abs(Track.Turn);
            MaxTurn=FMath::Max(MaxTurn,Turn);
            Sum+=Turn;
        }
        UE_LOG(LogTemp,Display,TEXT("Water curl %d tracks %d half-turn %.4f max %.4f"),
            S.Frame-48,Tracks.Num(),Sum/Tracks.Num(),MaxTurn);
    }
    // Interpolate depth and momentum separately. A tall dry obstruction
    // must not stretch the last wet triangle up a wall. Shorter surface
    // waves live inside the grid without changing the amount of water.
    // Before the first flux step the known volume still occupies
    // the cylinder. Interpolating the cell averages across a dry rim
    // here can put water 80 cm outside a plate that has not moved.
    constexpr double InnerRadius=FStreet::TankBoreRadius;
    const double FilledHead=First&&Seconds==0.f&&!Breached&&Origin.Equals(FStreet::Waterworks(),1.)?
        FStreet::TankHead(Volume()):0.;
    // Keep signed wake relief separate from ripple strength and dye.
    // The dry bank and the initial tank have no displaced film.
    // The signed excursion and two local derivatives travel together
    // through the existing surface scratch. The derivatives affect light
    // only, never the positions used for contact or the foam budget.
    TArray<FVector3f> WakeLift;
    // A uniform translation carries ripples but has no energy to
    // overturn a long wave. At each wet interface take the kinetic
    // energy in the frame of the two columns' common drift. Share it
    // equally between them and average the four directions. Dividing
    // by gravity gives a bound on squared wave height in cm².
    // Resolve the original long-wave vector and its perpendicular.
    // The projected energies add to exactly the same available work.
    constexpr float Kx=.011f,Ky=.004f,WaveK2=Kx*Kx+Ky*Ky;
    const double SwellK=FMath::Sqrt(double(WaveK2));
    const double Omega=FMath::Sqrt(FMath::Max(.0,Gravity*SwellK));
    double ClockSin,ClockCos;
    FMath::SinCos(&ClockSin,&ClockCos,Omega*Seconds);
    // XY hold the two energies. ZW are the corresponding
    // rates of extension along the wave normals, in inverse seconds.
    TArray<FVector4f> SwellEnergy;
    if(Deepest>69.f&&Gravity>0.f) {
        SwellEnergy.SetNumZeroed(Cells);
        for(int k=0;k<Cells;++k) if(H[k]>=1.f) {
            const float CU=Qx[k]/H[k],CV=Qy[k]/H[k];
            auto EdgeWork=[&](int j,float RunK,float SideK,float Spacing) {
                // The aperture limits the next discharge. Closing it
                // cannot cancel motion already in either wet column.
                if(H[j]<1.f) return;
                const float DU=CU-Qx[j]/H[j],DV=CV-Qy[j]/H[j];
                const float Depth=H[k]*H[j]/(H[k]+H[j]);
                const float Share=.125f*Depth/(Gravity*WaveK2);
                const float RunDelta=Kx*DU+Ky*DV,SideDelta=Kx*DV-Ky*DU;
                // Both neighbouring centres use half this directional
                // derivative. The next cell lies on the positive axis.
                const float HalfSlope=-.5f/(Spacing*WaveK2);
                const FVector4f Pair(Share*FMath::Square(RunDelta),Share*FMath::Square(SideDelta),
                    RunDelta*RunK*HalfSlope,SideDelta*SideK*HalfSlope);
                SwellEnergy[k]+=Pair;
                SwellEnergy[j]+=Pair;
            };
            const int Col=k%N,Line=k/N;
            if(Col<N-1) EdgeWork(k+1,Kx,-Ky,Channel.Position[Col+1]-Channel.Position[Col]);
            if(Line<N-1) EdgeWork(k+N,Ky,Kx,Channel.Position[Line+1]-Channel.Position[Line]);
        }
    }
    // Differential travel changes the wavelength of the ripple bands.
    // The local wave vector is the gradient of k dot (position - travel).
    // Limit each carrier before summing. The measured column, pressure
    // wakes, long swell and wave timing remain independent of this limit.
    TArray<FVector3f> RippleCeiling;
    if(!SwellRun.IsEmpty()&&Gravity>0.f&&FilledHead==0.) {
        RippleCeiling.Init(FVector3f(7.f),Cells);
        bool Shortened=false;
        for(int k=0;k<Cells;++k) if(H[k]>=1.f) {
            auto Gradient=[&](int Knot,int Spacing) -> FVector2f {
                const int Minus=Knot>0&&H[k-Spacing]>=1.f?-1:0;
                const int Plus=Knot+1<N&&H[k+Spacing]>=1.f?1:0;
                if(Minus==Plus) return FVector2f::ZeroVector;
                return (SwellRun[k+Plus*Spacing]-SwellRun[k+Minus*Spacing])/
                    (Channel.Position[Knot+Plus]-Channel.Position[Knot+Minus]);
            };
            const FVector2f East=FVector2f(1,0)-Gradient(k%N,1);
            const FVector2f North=FVector2f(0,1)-Gradient(k/N,N);
            auto Ceiling=[&](FVector2f Band) {
                const float K2=FMath::Square(Band|East)+FMath::Square(Band|North);
                if(K2<=FMath::Square(float(SlopeLimit)/7.f)) return 7.f;
                return float(SlopeLimit)/FMath::Sqrt(K2);
            };
            RippleCeiling[k]=FVector3f(Ceiling(FVector2f(.019f,.016f)),Ceiling(FVector2f(.038f,-.042f)*.42f),
                Ceiling(FVector2f(.027f,.079f)*.26f));
            Shortened|=RippleCeiling[k].GetMin()<7.f;
        }
        if(!Shortened) RippleCeiling.Reset();
    }
    // A loose course can seal an opening as completely as a
    // standing wall. Residual water below the dry threshold is
    // not an exposed bed into which the adjacent column can fall.
    auto Wall=[this](int k) {
        return H[k]<.04f&&(Bed[k]>=1499.f||(!Aperture.IsEmpty()&&Aperture[k]<=0.f));
    };
    static constexpr double BareSheet=-3.;
    static constexpr float FilmCode=.127f;
    const float* WaterAir=Froth.GetData();
    auto Waterline=[this,Row,Across,&WaterBows,&WaterAir,&Wall,&Patches,&Tracks,&ContactLoads,&WakeLift,&RippleCeiling,&SwellEnergy,SwellK,Omega,ClockSin,ClockCos,Breached,FilledHead,Absorption=S.Tune.BloodAbsorption](int i) {
        const auto& X=MeshX.Detail[MeshBounds.Min.X+i%Row];
        const auto& Y=MeshY.Detail[MeshBounds.Min.Y+i/Row];
        if(FilledHead>0.) {
            // Map the last complete row of source cells to the top
            // ring. The next row follows those bearings to the floor.
            constexpr double RingCell=int(InnerRadius/Width)*Width;
            const V Grid(X.Position,Y.Position,0.);
            const double Band=Grid.GetAbsMax();
            const V RingPoint=Grid.BoundToCube(RingCell).GetSafeNormal();
            const double Depth=FilledHead*FMath::Clamp(1.-(Band-RingCell)/Width,0.,1.);
            P[i]=RingPoint*(InnerRadius*FMath::Min(1.,Band/RingCell))+Up*Depth;
            Colors[i]=FColor(0,128,128,Band<=RingCell+Width?255:0);
            UV[i]=FVector2D(Grid.X,Grid.Y)*.0026;
            FoamTravel[i]=FVector2D::ZeroVector;
            Pigment[i]=FVector2D::ZeroVector;
            return;
        }
        const int Base=X.Cell+N*Y.Cell;
        const float FX=X.Fraction,FY=Y.Fraction;
        auto Mix=[&](auto Value) {
            return FMath::Lerp(FMath::Lerp(Value(Base),Value(Base+1),FX),
                FMath::Lerp(Value(Base+N),Value(Base+N+1),FX),FY);
        };
        // Light crosses the full water column. A deeper flow can
        // carry the same pigment at a lower concentration.
        float Column=Dye.IsEmpty()?0.f:Mix([&](int k){return H[k]*Dye[k];});
        if(!Filaments.IsEmpty()) {
            const double Far=FMath::Max(FMath::Abs(X.Position),FMath::Abs(Y.Position))/Width;
            if(Far<DetailRadius) {
                const double Fine=DetailSample(Filaments,X.Position/PitchCm+MidPoint,Y.Position/PitchCm+MidPoint);
                Column=FMath::Lerp(Fine,double(Column),FMath::SmoothStep(double(DetailRadius-1),double(DetailRadius),Far));
            }
        }
        Pigment[i]=FVector2D(1.f-FMath::Exp(-Absorption*Column),0.);
        const float Water=Mix([&](int k){return H[k];});
        const float Solid=Mix([&](int k){return Wall(k)?1.f:0.f;});
        constexpr double SheetOffset=.79;
        V At(X.Position,Y.Position,BareSheet);
        if(Water<VisibleWaterDepth) {
            // A transparent endpoint still fixes the height of the wet
            // triangle. Continue a pool to a raised bank without lifting
            // it over the bank or joining two different water levels.
            const int Cell=Base+int(FX>.5f)+N*int(FY>.5f);
            if(Solid>.5f||Bed[Cell]>0.f) {
                double LevelSum=0.,LowWater=DBL_MAX;
                int WetCount=0;
                for(int k:{Cell-1,Cell+1,Cell-N,Cell+N}) {
                    if(k<0||k>=Cells||FMath::Abs(k%N-Cell%N)>1||H[k]<.04f) continue;
                    const double AdjacentLevel=Bed[k]+H[k];
                    LevelSum+=AdjacentLevel;
                    LowWater=FMath::Min(LowWater,AdjacentLevel);
                    ++WetCount;
                }
                if(WetCount&&Solid>.5f) At.Z=LevelSum/WetCount;
                else if(LowWater<=Bed[Cell]) At.Z=FMath::Min(double(Bed[Cell]),LowWater+SheetOffset);
            }
            P[i]=At;Colors[i]=FColor(0,128,128,0);UV[i]=FVector2D(At.X,At.Y)*.0026;
            FoamTravel[i]=FVector2D::ZeroVector;
            return;
        }
        // The unblocked side supplies the elevation. A newly opened
        // dry cell meets its bed at the toe of the advancing front,
        // without lifting the water above a dry curb.
        const float Wet=Mix([&](int k) {return H[k]*(Bed[k]+H[k]);})/Water;
        auto Height=[&](int k) {
            return H[k]>=.04f?Bed[k]+H[k]:Wall(k)?0.f:FMath::Min(Bed[k],Wet);
        };
        float Level=Mix(Height)/FMath::Max(.00001f,1.f-Solid);
        const float AirLevel=Level;
        // H contains cell averages. The deep sheet needs a continuous
        // slope through those cells. Integrate the linear surface over
        // one cell width with a quadratic B-spline on the uniform grid.
        // Leave the thin leading edge and the exact shoreline untouched.
        const float Range=FMath::Max(FMath::Abs(X.Position),FMath::Abs(Y.Position));
        // The quadratic reconstruction takes one eighth of a deep
        // step off its upper knot and puts it on the lower one. A
        // thin receiving cell used to switch to the linear shoreline
        // halfway down that face, dropping the matching lower lobe.
        // Carry the donor's interpolation weight across the same wet
        // interface the plate just opened. Depth and flux stay local.
        float ColumnDepth=Water;
        if(Breached&&Water<2.4f*Width&&Range<8.f*Width) {
            ColumnDepth=Mix([&](int k) {
                if(H[k]<.04f||Bed[k]>=1499.f||Aperture[k]<=0.f) return H[k];
                const double R2=V::DistSquared2D(AtCell(k),Origin);
                if(R2<=523.*523.||R2>=653.*653.) return H[k];
                float Donor=H[k];
                for(int j:{k-1,k+1,k-N,k+N}) {
                    if(H[j]<=Donor||Bed[j]>=1499.f||Aperture[j]<=0.f) continue;
                    if(V::DistSquared2D(AtCell(j),Origin)<=523.*523.) Donor=H[j];
                }
                return Donor;
            });
        }
        const float Deep=FMath::SmoothStep(Width,2.4f*Width,ColumnDepth)*(1.f-FMath::SmoothStep(30.f*Width,31.f*Width,Range));
        if(Deep>0.f) {
            const int ColumnOffset=FX>.5f,RowOffset=FY>.5f;
            const int Cell=Base+ColumnOffset+RowOffset*N;
            const float X0=FX-ColumnOffset,Y0=FY-RowOffset;
            const float WX[]={.5f*FMath::Square(.5f-X0),.75f-X0*X0,.5f*FMath::Square(.5f+X0)};
            const float WY[]={.5f*FMath::Square(.5f-Y0),.75f-Y0*Y0,.5f*FMath::Square(.5f+Y0)};
            float Sum=0.f,Weight=0.f;
            for(int y=-1;y<=1;y++) for(int x=-1;x<=1;x++) {
                const int k=Cell+x+y*N;
                if(Wall(k)||(x&&y&&Wall(Cell+x)&&Wall(Cell+y*N))) continue;
                const float Wgt=WX[x+1]*WY[y+1];
                Sum+=Wgt*Height(k);
                Weight+=Wgt;
            }
            if(Weight>0.f) Level=FMath::Lerp(Level,Sum/Weight,Deep);
        }
        // A release through a steep opening falls in corrugated
        // folds. Carry transverse gravity waves down that face. Keep
        // the pressure knots and the mean of every line between them.
        if(FMath::Max(FMath::Max(H[Base],H[Base+1]),FMath::Max(H[Base+N],H[Base+N+1]))>Width) {
            struct FFoldStream {float Step,Head,Delay,Drift;};
            auto Drop=[&](int a,int b,const TArray<float>& Flux,const TArray<float>& Crossflow)->FFoldStream {
                if(H[a]<.04f||H[b]<.04f||Bed[a]>=1499.f||Bed[b]>=1499.f||
                    (!Aperture.IsEmpty()&&(Aperture[a]<=0.f||Aperture[b]<=0.f))) return {};
                const float Diff=(Bed[b]+H[b])-(Bed[a]+H[a]);
                const int Toe=Diff>0.f?a:b;
                const float Speed=(Diff>0.f?-Flux[Toe]:Flux[Toe])/H[Toe];
                if(Speed<=0.f||Gravity<=0.f) return {};
                // Even below a 45 degree grade, fast outflow can cross
                // a cell before gravity catches the descending surface.
                // Compare the wet drop with g/2 * (Width/Speed)^2.
                // This sets the onset only. The actual elevation change
                // still bounds the two zero-mean waves below.
                const float FallGrade=2.f*FMath::Min(FMath::Abs(Diff),H[Toe])*Speed*Speed/(Gravity*Width);
                const float DropCm=FMath::Max(FMath::Abs(Diff),FallGrade);
                if(DropCm<=Width) return {};
                const float Drive=FMath::SmoothStep(0.f,FMath::Sqrt(2.f*Gravity*Width),Speed);
                const float Onset=Drive*FMath::SmoothStep(Width,3.f*Width,DropCm);
                // Only a submerged toe can carry a returning roll. Limit its
                // head by the wet step, the depth beneath it and kinetic head.
                // Gravity uses part of that head during the crossing.
                const float Room=FMath::Min3(FMath::Abs(Diff),H[Toe]-FMath::Abs(Diff),Speed*Speed/(2.f*Gravity));
                if(2.f*Room*Speed*Speed<=Gravity*Width*Width) return {Diff*Onset,0.f,0.f,0.f};
                const float Delay=Width/Speed;
                return {Diff*Onset,Onset*(Room-.5f*Gravity*Delay*Delay),Delay,Delay*Crossflow[Toe]/H[Toe]};
            };
            auto Fold=[&](FFoldStream A,FFoldStream B,float Blend,const FMeshAxis& Axis,const FMeshAxis::FPoint& Knot,double Side) {
                if((A.Step==0.f&&B.Step==0.f)||Knot.Fraction==0.f) return .0;
                const int Steps=Axis.Sample[Knot.Cell+1]-Axis.Sample[Knot.Cell];
                if(Steps<3) return .0;
                const double T=Knot.Fraction,Q=T*(1.-T);
                // Both basis functions sum to zero at the actual
                // subdivision count, including a changing mesh focus.
                const double Odd=Q*(1.-2.*T);
                const double Even=Q*(1.-Q*(5.*Steps*Steps/(Steps*Steps+1.)));
                const double LongRate=FMath::Sqrt(.032*Gravity),ShortRate=FMath::Sqrt(.061*Gravity);
                const double Long=.032*Side-Seconds*LongRate,Short=.061*Side+Seconds*ShortRate;
                const double Crest=FMath::Sin(Long+.67*FMath::Sin(Short));
                auto Roll=[&](FFoldStream Feed) {
                    if(Feed.Head<=0.f) return .0;
                    // Sample the same transverse wave one transit upstream.
                    // Odd has equal end slopes; Even reverses the second.
                    // Fit the donor and carried slopes in flow order.
                    const double Carried=FMath::Sin(Long+LongRate*Feed.Delay-.032*Feed.Drift+
                        .67*FMath::Sin(Short-ShortRate*Feed.Delay-.061*Feed.Drift));
                    return .5*Feed.Head*((Crest+Carried)*(Feed.Step<0.f?-Odd:Odd)+(Carried-Crest)*Even);
                };
                return FMath::Lerp(A.Step,B.Step,Blend)*(.33*Odd*Crest+.14*Even*FMath::Cos(Short-.41*Long))+
                    FMath::Lerp(Roll(A),Roll(B),double(Blend));
            };
            Level+=float(Fold(Drop(Base,Base+1,Qx,Qy),Drop(Base+N,Base+N+1,Qx,Qy),FY,MeshX,X,Y.Position)+
                Fold(Drop(Base,Base+N,Qy,Qx),Drop(Base+1,Base+N+1,Qy,Qx),FX,MeshY,Y,X.Position));
        }
        const float U=Mix([&](int k){return Qx[k];})/FMath::Max(Water,1.f);
        const float W=Mix([&](int k){return Qy[k];})/FMath::Max(Water,1.f);
        // The receiving cell collects air at the bottom of the drop.
        // Interpolating it like a depth carries that air right up the
        // face. Above one cell, only the receiver's velocity head can
        // carry it higher. Keep the two knots and the advected field.
        const float Air=Froth.IsEmpty()?0:Mix([&](int k) {
            const float Fraction=WaterAir[k];
            if(!Breached||Range>=8.f*Width||Gravity<=0.f||Fraction<=0.f||H[k]<.04f) return Fraction;
            return Fraction*FoamReach(*this,k,AirLevel);
        });
        const float Speed=FMath::Sqrt(U*U+W*W);
        const double Churn=FMath::Clamp(Speed/550.+Air*.35,0.,1.);
        // All three ripple bands and their cross modulation travel in
        // the water frame. A fixed phase offset from the current speed
        // leaves the ripples behind in steady flow and jumps at a gate.
        const FVector2f SwellTravel=SwellRun.IsEmpty()?FVector2f(U,W)*Seconds:
            Mix([&](int k){return SwellRun[k]*H[k];})/Water;
        FVector2D SwellOffset=FVector2D::ZeroVector;
        const double TideX=At.X-SwellTravel.X,TideY=At.Y-SwellTravel.Y;
        const double Shear=FMath::Sin(TideY*.016-TideX*.009+Seconds*1.35);
        const double A=TideX*.019+TideY*.016-Seconds*4.4+Shear*1.57;
        const double B=TideX*.038-TideY*.042+Seconds*8.6;
        const double C=TideY*.079+TideX*.027-Seconds*11.7+.71*FMath::Sin(B*.37+A);
        const double Warp=FMath::Sin(.37*B+.41*FMath::Sin(A+.3*C));
        const double CrestA=FMath::Sin(A+.55*FMath::Cos(B)+Warp),CrestB=.42*FMath::Cos(B-.57*Warp),CrestC=.26*FMath::Sin(C);
        const double Agitation=CrestA+CrestB+CrestC;
        // Reserve headroom for the measured wave. Keep the pressure
        // response legible in the normals even in a churning current.
        const double Limit=FMath::Min(6.f,.68f*Water);
        const double WaveHeight=Limit*FMath::Tanh(RippleAt(At)/Limit);
        const double Breaking=FMath::SmoothStep(.028,.37,FMath::Abs(WaveHeight));
        Pigment[i].Y=Breaking;
        const double Torrent=FMath::SmoothStep(69.,380.,double(Water))*Churn;
        // A tall surge carries a longer gravity wave. Giving this
        // height to the short ripples folded the fine triangles and
        // made the face of the wave look like shards of ice.
        const double Chop=FMath::Min(7.f,Water*.14f)*Churn*(1.-.84*Breaking)*(1.-.71*Torrent);
        const double Drift=FMath::Min(PitchCm*.28,Chop*.61)*FMath::Cos(A+.42*FMath::Sin(B))/FMath::Max(1.f,Speed);
        At.X+=U*Drift;At.Y+=W*Drift;
        // Short crests break locally. Apply advected air separately
        // below, after the long swell has reshaped these crests.
        double Foam=Churn*.018;
        double ChopLift=Chop*Agitation;
        if(!RippleCeiling.IsEmpty()&&Chop>0.) {
            const FVector3f Bound=Mix([&](int k){return RippleCeiling[k];});
            if(Chop>Bound.GetMin()) ChopLift=CrestA*FMath::Min(Chop,double(Bound.X))+
                CrestB*FMath::Min(Chop,double(Bound.Y))+CrestC*FMath::Min(Chop,double(Bound.Z));
        }
        At.Z=Level+SheetOffset+ChopLift+WaveHeight;
        Foam+=.31*FMath::SmoothStep(.41,2.4,WaveHeight);
        const int Patch=(i/Row/Tile)*Across+(i%Row)/Tile;
        if(Patches[Patch].Returns) {
            // Perturb the actual reflected slope. Returning drops
            // are submerged here and release no second foam packet.
            const double ReturnLift=Limit*FMath::Tanh(DropHeight(At,Patches[Patch].Returns)/Limit);
            At.Z+=ReturnLift;
            Pigment[i].Y=FMath::Max(Pigment[i].Y,FMath::SmoothStep(.028,.37,FMath::Abs(ReturnLift)));
        }
        // Resolve pressure ridges below the 91 cm grid spacing.
        // Each section follows its local velocity (including rotation).
        // A hollow behind the crest keeps the surface from ballooning.
        double Head=0.,Raised=0.,Lace=0.,SmoothWater=0.,Steepness=0.;
        double OrbitX=0.,OrbitY=0.,OrbitBudget=0.;
        FVector2D BowShift=FVector2D::ZeroVector;
        double BowDemand=0.;
        // A centred difference retains sin(q)/q of a travelling slope.
        // Use the physical pitch in each direction and fade the recovery
        // below three samples, reaching zero at the two-sample limit.
        auto HalfPitch=[](const FMeshAxis& Axis,int Vertex) {
            if(Vertex<=0||Vertex+1>=Axis.Detail.Num()) return 0.;
            return .5*(Axis.Detail[Vertex+1].Position-Axis.Detail[Vertex-1].Position);
        };
        auto LostSlope=[](double Advance,double Grade) {
            const double Q=FMath::Abs(Advance);
            if(Q>=UE_DOUBLE_PI||Q<1.e-6) return 0.;
            const double Resolved=1.-FMath::SmoothStep(2.*UE_DOUBLE_PI/3.,UE_DOUBLE_PI,Q);
            return Resolved*Grade*(1.-FMath::Sin(Q)/Q);
        };
        const double PitchX=HalfPitch(MeshX,MeshBounds.Min.X+i%Row);
        const double PitchY=HalfPitch(MeshY,MeshBounds.Min.Y+i/Row);
        double MissingX=0.,MissingY=0.;
        // Opposing waves and their compensating troughs add before
        // the slope and foam pass. A crossing has a single surface.
        const uint32 Lane=(1u<<(i%Row%Tile))|(1u<<(Tile+i/Row%Tile));
        for(auto Ref:Patches[Patch].Wakes) {
            if((Ref.Mask&Lane)!=Lane) continue;
            const auto& Track=Tracks[Ref.Id];
            const V D=At-Track.Centre;
            const double Along=D|Track.Along;
            if(FMath::Abs(Along)>2.3) continue;
            const double AcrossWake=(D|Track.Side)+Track.Shear*Warp*Along;
            if(FMath::Abs(AcrossWake)>2.4) continue;
            // Each released wave has a crest and a compensating trough.
            // Advect its bubbles over that same slope. Disturb the
            // reflected image even as the last bubbles disperse.
            const double D2=Along*Along+AcrossWake*AcrossWake;
            const double T=Track.Turn/(1.+.64*D2);
            // CarryWakes has turned the normal with the local velocity
            // gradient. Use it for both elevation and orbital flow.
            // Vorticity still affects the air caught in this crest.
            const double Wake=Track.Pressure*FMath::Exp(-D2);
            const double Shape=Track.Even*(1.-2.*AcrossWake*AcrossWake)+Track.Odd*AcrossWake;
            const double WakeEnvelope=Wake*Track.HeightScale;
            const double WaveLift=WakeEnvelope*Shape;
            Head+=WaveLift;
            // Differentiate the released crest across the packet. Its
            // profile coordinate and Side already include 1/Sigma.
            // Leave the along-crest envelope and the mesh warp alone.
            const double Grade=WakeEnvelope*(Track.Odd-4.*Track.Even*AcrossWake)-2.*AcrossWake*WaveLift;
            MissingX+=LostSlope(FMath::Sqrt(6.)*Track.Side.X*PitchX,Grade*Track.Side.X);
            MissingY+=LostSlope(FMath::Sqrt(6.)*Track.Side.Y*PitchY,Grade*Track.Side.Y);
            const double Orbit=WaveLift*Track.Orbit;
            OrbitX+=Track.Side.X*Orbit;
            OrbitY+=Track.Side.Y*Orbit;
            OrbitBudget+=FMath::Abs(WaveLift)*Track.InverseLimit;
            // Negative integral of the same Gaussian profile across the
            // wave. The material returns to rest on both sides. Bound
            // overlapping excursions even at nodes of zero elevation.
            const double LabelShift=WakeEnvelope*Track.FilmOrbit*(.5*Track.Odd-AcrossWake*Track.Even);
            BowShift.X+=Track.Side.X*LabelShift;
            BowShift.Y+=Track.Side.Y*LabelShift;
            BowDemand+=WakeEnvelope*Track.InverseLimit;
            const double Positive=FMath::Max(.0,WaveLift);
            Raised+=Positive;
            Steepness+=Positive*Track.WaveNumber;
            const double Strip=FMath::Max(.0,Shape-.4*AcrossWake*AcrossWake);
            Lace+=Wake*Strip*(.045+.15*Track.Aeration+.038*Warp+.095*FMath::Abs(T));
            if(Wake>.035&&Track.Aeration>SmoothWater)
                SmoothWater=FMath::Max(SmoothWater,Track.Aeration*FMath::SmoothStep(.035,FullWake,Wake));
        }
        // A spreading pressure wave can still bend reflections long
        // after it stops breaking. Let coincident crests build steepness
        // together. A crossing trough then cancels their breaking energy.
        // The current still carries air entrained on earlier strokes.
        if(Lace>0.&&Raised>0.) {
            const double LoadRatio=FMath::Max(Steepness/SlopeLimit,Raised/(DraftLimit*Water));
            Lace*=FMath::Square(FMath::Min(1.,LoadRatio));
            if(Head<Raised) Lace*=FMath::Square(FMath::Max(.0,Head)/Raised);
        }
        // Keep the smooth face of an isolated crest or trough. Where
        // opposing waves cancel, let the current's ripples show through.
        // Head = sum of crests minus the depth of all troughs.
        const double Excursion=2.*Raised-Head;
        if(SmoothWater>Pigment[i].Y&&Excursion>0.)
            Pigment[i].Y=FMath::Max(Pigment[i].Y,SmoothWater*(FMath::Abs(Head)/Excursion));
        for(int k:Patches[Patch].Hulls) {
            const auto& Bow=WaterBows[k];
            const V D=(At-Bow.Point)/Bow.Radius;
            const double Run=D|Bow.Axis;
            if(Run>1.8||Run<-3.6) continue;
            const double Flank=D.Y*Bow.Axis.X-D.X*Bow.Axis.Y;
            const double Side=FMath::Abs(Flank);
            if(Side>2.39) continue;
            const double CrestHead=Bow.Head(Flank);
            const double Aft=FMath::Max(.0,-Run);
            const double Notch=FMath::Sqrt(FMath::Square(FMath::Max(0.,Run))+Side*Side);
            const double Phase=(Notch-1.-.33*Aft+.066*Agitation)/(.29+.085*Aft);
            if(Phase>3.||Phase<-4.) continue;
            const double Crest=FMath::Exp(-Phase*Phase);
            const double Fall=FMath::Exp(-FMath::Square((Phase+1.44)/1.31));
            const double Trail=1.-FMath::SmoothStep(.13,3.55,Aft);
            const double Leading=FMath::SmoothStep(-1.1,.62,Run);
            Head+=CrestHead*(Crest*(.39+.61*Leading)-(.29-.13*Leading)*Fall)*Trail;
            Foam+=FMath::Min(1.,CrestHead*.09)*Crest*Trail*Leading*(.19+.15*Warp);
        }
        // Overlapping crests lose their short-wave energy as they
        // break. Limit the surface excursion by the local depth.
        const double Cap=FMath::Min(42.,Water*(Head<0.?.095:.32));
        const double Deflection=Cap*FMath::Tanh(Head/Cap);
        At.Z+=Deflection;
        // Apply the same depth limit as the combined pressure head.
        const double PressureSlope=1.-FMath::Square(Deflection/Cap);
        MissingX*=PressureSlope;MissingY*=PressureSlope;
        // The returning lip and the pressure wave use the same material
        // channel. Preserve the measured slope as the wake leaves a leg.
        Pigment[i].Y=FMath::Max(Pigment[i].Y,FMath::SmoothStep(.11,1.56,FMath::Abs(Deflection)));
        // Air rides the overturning lip. A steep but accelerating
        // sheet below it remains translucent. Resolve the crest over
        // metres, leaving the finer scales for rain and spray.
        const double SwellDraft=Water-69.;
        if(SwellDraft>0.&&Churn>0.&&!SwellEnergy.IsEmpty()) {
            const FVector4f Work=Mix([&](int k){return SwellEnergy[k];});
            const double Energy=Work.X+Work.Y;
            if(Energy>0.) {
                // In deep water omega^2 = g |k|. Resolve opposing waves
                // together. A still lane stands, and the downstream
                // branch takes over when the flow outruns the crest.
                // The two branches account for drift up to the wave
                // speed. Faster water carries both downstream. Bound
                // the time traced through the current velocity field by
                // local shear. Work times g/depth measures the relative
                // velocity variance, so k squared scales it to phase variance.
                const double PhaseRate2=WaveK2*Gravity*Energy/Water;
                const double PhaseAge=Seconds/FMath::Sqrt(1.+PhaseRate2*Seconds*Seconds);
                auto Roll=[&](double Phase,double DriftRate,double Extension,double WorkCm2,double DriftPhase) {
                    const double Branch=FMath::Clamp(DriftRate,-Omega,Omega);
                    // In an expanding current a parcel started slower
                    // than it arrives. Trace at the upstream velocity,
                    // solving distance = age * (speed - rate * distance).
                    // Never extend the shear-limited trace in compression.
                    const double Expand=FMath::Max(0.,Extension),Excess=DriftRate-Branch;
                    const double Backtrace=Excess*PhaseAge/(1.+Expand*PhaseAge);
                    double SinPhase,CosPhase;
                    FMath::SinCos(&SinPhase,&CosPhase,Phase-Backtrace);
                    // For a linear expansion each pair of opposite faces
                    // supplies h (width du/dx)^2 / (8 g) to EdgeWork.
                    // Keep that work on the spreading solution. Shear can
                    // carry the free wave at its intrinsic speed relative
                    // to the current when both branches flow downstream.
                    const double Stretch=.125*Water*FMath::Square(Width*Expand)/Gravity;
                    if(Excess!=0.&&WorkCm2>Stretch) {
                        const double Downstream=Excess*Excess;
                        const double Share=(1.-Stretch/WorkCm2)*Downstream/(Downstream+PhaseRate2);
                        // Combine waves, never angles across a phase wrap.
                        // Both the film and height use this same wave.
                        double Sine,Cosine;
                        FMath::SinCos(&Sine,&Cosine,Phase-(SwellRun.IsEmpty()?DriftRate*Seconds:DriftPhase));
                        CosPhase=FMath::Lerp(CosPhase,Cosine,Share);
                        SinPhase=FMath::Lerp(SinPhase,Sine,Share);
                    }
                    // The two travelling branches add in height and
                    // subtract in horizontal orbit. Use the same phases.
                    const double InPhase=CosPhase*ClockCos,OutPhase=SinPhase*ClockSin;
                    const double Bias=Branch/Omega;
                    // Z is the horizontal excursion in the wave frame.
                    // Its time derivative is Omega * Y, with no net drift.
                    return V(InPhase+OutPhase*Bias,InPhase*Bias+OutPhase,
                        Bias*CosPhase*ClockSin-SinPhase*ClockCos);
                };
                const double Long=FMath::Sqrt(Work.X),Side=FMath::Sqrt(Work.Y);
                const auto AlongWave=Roll(Kx*At.X+Ky*At.Y,Kx*U+Ky*W,Work.Z,Work.X,Kx*SwellTravel.X+Ky*SwellTravel.Y);
                const auto SideWave=Roll(Kx*At.Y-Ky*At.X,Kx*W-Ky*U,Work.W,Work.Y,Kx*SwellTravel.Y-Ky*SwellTravel.X);
                const double Rise=Long*AlongWave.X+Side*SideWave.X;
                // Keep the 1 + .24 peak envelope even where both
                // crests meet. Crossing work cannot buy extra foam.
                const double Span=FMath::Sqrt(Energy);
                const double CrestScale=FMath::Max(Span,(Long+Side)/1.24);
                const double Swell=Rise/CrestScale;
                const double PeakRise=FMath::Min(24.,Water*.13);
                const double Reserve=FMath::Min(1.,Energy/FMath::Square(PeakRise));
                // The two branches can reach 1.24 times their shared
                // scale. Reserve their trough above the short-wave layer.
                // A small wave needs only its own draft, even as the deep
                // white water subsides. Keep the same shear and peak caps.
                const double HighWater=Churn*FMath::Min3(PeakRise,Span,SwellDraft/1.24);
                At.Z+=HighWater*Swell;
                // Deep surface speed is omega times the signed excursion.
                // Transport only the film, sharing the existing wake limit.
                const double OrbitScale=HighWater/CrestScale;
                const double RunOrbit=OrbitScale*Long*AlongWave.Y;
                const double CrossOrbit=OrbitScale*Side*SideWave.Y;
                const double LongShift=Long*AlongWave.Z,SideShift=Side*SideWave.Z;
                SwellOffset=FVector2D(Kx*LongShift-Ky*SideShift,Ky*LongShift+Kx*SideShift)*(OrbitScale/SwellK);
                OrbitX+=(Kx*RunOrbit-Ky*CrossOrbit)*(Omega/SwellK);
                OrbitY+=(Ky*RunOrbit+Kx*CrossOrbit)*(Omega/SwellK);
                OrbitBudget+=(FMath::Abs(RunOrbit)+FMath::Abs(CrossOrbit))/FMath::Min(SlopeLimit/SwellK,DraftLimit*Water);
                const double Crest=FMath::SmoothStep(.38,1.18,Swell+.14*Warp);
                const double Overturn=Torrent*Reserve;
                Foam=Foam*(1.-.71*Overturn)+Overturn*Crest*(.46+.33*Air);
                Pigment[i].Y=FMath::Max(Pigment[i].Y,.42*Overturn*(1.-Crest));
            }
        }
        // EndBreaker supplies covered area. AdvectFoam transports and
        // drains it. Combine with the uncovered part of the crest once,
        // independent of bulk speed. SheetWater resolves individual bubbles.
        Foam+=FMath::Max(.0,1.-Foam)*Air;
        // The released bow and the return from a tread share one
        // surface. A trough can swallow a crest from either source.
        // Leave the air already in the current alone.
        double CombinedLift=Deflection,PositiveLift=FMath::Max(.0,Deflection);
        auto ReturnWave=[&](double Height,double WaveNumber,double White) {
            At.Z+=Height;
            CombinedLift+=Height;
            if(Height<=0.) return;
            PositiveLift+=Height;
            // Spend only the fraction of a breaking wave's energy
            // present at this point. Use the smaller of the steepness
            // and depth limits for the local crest amplitude.
            const double BreakHeight=FMath::Min(SlopeLimit/WaveNumber,DraftLimit*Water);
            Lace+=White*FMath::Square(FMath::Min(1.,Height/BreakHeight));
        };
        for(int k:Patches[Patch].Impacts) {
            const auto& Ring=Rings[k];
            const auto& RangeRing=ContactLoads[k];
            const auto& Load=RangeRing.Load;
            const V& RootSite=RangeRing.Root;
            const double D2=V::DistSquared2D(At,RootSite);
            if(Ring.Ejection>0.f) {
                if(D2<RangeRing.Near2||D2>RangeRing.Far2) continue;
                // The fast tips travel farther and return later than
                // the film beside them. Continue each arc from where
                // that part of the sheet actually fell back into the pool.
                const double Lift=Ring.Ejection/Gravity;
                const double LipSpeed=.29*Ring.Ejection+.34*Ring.Speed;
                const double Phi=FMath::Atan2(At.Y-RootSite.Y,At.X-RootSite.X);
                auto Lip=Ring.Lip(Phi);
                // Water drawn into the ascending rim leaves a hollow behind it.
                // Keep the leading contact line attached to the actual lip.
                double Arrival=2.*Lift*Lip.Height;
                if(Ring.ReleasedTips&&Lip.Jet>0.&&FMath::Min(Arrival,double(Ring.Age))>Ring.PinchTime(Gravity)) {
                    const double Shed=Ring.PinchTime(Gravity);
                    const double Released=Lip.Jet*Ring.TipShare(Phi*(FRing::TipCount/(2.*PI)));
                    if(Released>0.) {
                        // DrawCrowns keeps the travel before pinch. After
                        // it, z/g = t*(Lift*Height - t/2) - Loss*(t-Shed).
                        // Freeze the radial footprint at this same return.
                        const double Loss=Lift*FRing::JetRise*Released;
                        const double RiseTime=Lift*Lip.Height-Loss;
                        Arrival=RiseTime+FMath::Sqrt(RiseTime*RiseTime+2.*Loss*Shed);
                        Lip.Jet-=Released*FMath::Max(.0,1.-Shed/FMath::Min(Arrival,double(Ring.Age)));
                    }
                }
                const double Elapsed=Ring.Age-Arrival;
                const double TravelTime=FMath::Max(.0,Elapsed);
                const double Lifetime=1.-FMath::SmoothStep(.79,1.17,double(Ring.Age));
                const double RootWidth=Lip.Footprint(.0);
                double Mouth=(Lip.Seat+LipSpeed*Ring.Age)*RootWidth;
                double InFlight=FMath::Sqrt(Load.BaseRate)*FMath::SmoothStep(0.,.26,double(Ring.Age)/Arrival);
                if(RangeRing.Inward>0.) {
                    // A loaded lip strikes the water at its rim. The return
                    // crest still has to cross the opening. Contract both
                    // sides of the signed profile at that same phase speed.
                    const double Opening=(Lip.Seat+LipSpeed*Arrival)*RootWidth;
                    const double Closed=Arrival+Opening/RangeRing.Inward;
                    if(Elapsed>0.) Mouth=Opening-RangeRing.Inward*Elapsed;
                    InFlight*=Lifetime*(1.-FMath::SmoothStep(.51*Arrival,Closed,double(Ring.Age)));
                } else InFlight*=1.-FMath::SmoothStep(.51,1.14,double(Ring.Age)/Arrival);
                if(InFlight>0.&&Mouth>0.) {
                    const double Distance=FMath::Sqrt(D2)/Mouth;
                    const double Inside=1.-FMath::SmoothStep(.46,1.06,Distance);
                    const double Rim=FMath::Exp(-11.*FMath::Square(Distance-1.11));
                    const double Drawn=InFlight*FMath::Min(1.37*Ring.Amplitude,.31*Water);
                    ReturnWave(Drawn*(.42*Rim-Inside),ReturnK,0.);
                    Pigment[i].Y=FMath::Max(Pigment[i].Y,InFlight*Rim);
                }
                const double Emerge=FMath::SmoothStep(-.56*Lift,.25*Lift,Elapsed);
                const double Span=Lip.Footprint();
                const double Round=(Lip.Seat+LipSpeed*FMath::Min(Arrival,double(Ring.Age)))*Span;
                const double Landing=Round+Load.Stretch(Lip);
                // Capillary tension rounds out the short lobes before
                // they propagate into the wider gravity wave.
                const double Mean=(Ring.Radius+LipSpeed*1.41*Lift)*.88;
                // The longest fingers can land beyond the mean radius.
                // Bound the peak inward speed of smoothstep so rounding
                // those tips cannot pull the travelling front backwards.
                const double RoundTime=Ring.Upstream.IsZero()?.32:
                    FMath::Max(.32,1.5*(Landing-Mean)/FMath::Max(1.,RangeRing.Group));
                const double Front=FMath::Lerp(Landing,Mean,FMath::SmoothStep(.0,RoundTime,Elapsed))
                    +TravelTime*RangeRing.Group;
                if(D2>FMath::Square(Front+41.)||D2<FMath::Square(FMath::Max(0.,Front-73.))) continue;
                const double DistanceCm=FMath::Sqrt(D2);
                const double Wave=DistanceCm-Front;
                // A cylindrical gravity wave carries the same energy over
                // a growing circumference. Damping removes the short wake first.
                // Kinetic energy falls as 1/m under entrainment. Distribute
                // the remaining energy around the longer, stretched edge.
                const double Decay=Emerge*FMath::Sqrt(Load.BaseRate*Round/FMath::Max(Landing,Front))*Lifetime;
                const double SpreadRate=Wave>0.?.0042:.00081;
                // The returning pulse spans the finite contact at the root.
                // Match each spoke to a circular patch of radius r. Its
                // projected variance is r^2/4, so a Gaussian of equal variance
                // transmits exp(-k^2 r^2/8) of the short gravity wave. The
                // displaced mouth above still follows the entire contact.
                const double PhaseSpan=ReturnK*Lip.Seat*RootWidth;
                const double Band=FMath::Exp(-Wave*Wave*SpreadRate-.125*PhaseSpan*PhaseSpan)*Decay;
                const double CrestAngle=ReturnK*Wave+.00041*Wave*Wave-TravelTime*RangeRing.PhaseSlip;
                const double Peak=FMath::Min(1.23*Ring.Amplitude,double(Water)*.46);
                const double Rise=Band*FMath::Cos(CrestAngle)*Peak;
                if(RangeRing.Inward>0.&&Elapsed>0.&&DistanceCm>PitchCm&&Band>0.) {
                    // Once the lip lands, its travelling crest carries the
                    // film out and the following trough draws it back.
                    // Ramp over the same handoff as the emerging wave.
                    // The hollow still attached to the sheet adds no drift.
                    const double MovingRise=Rise*FMath::SmoothStep(.0,.25*Lift,Elapsed);
                    const double RimOrbit=Gravity*MovingRise/(RangeRing.Inward*DistanceCm);
                    OrbitX+=(At.X-RootSite.X)*RimOrbit;
                    OrbitY+=(At.Y-RootSite.Y)*RimOrbit;
                    OrbitBudget+=FMath::Abs(MovingRise)/FMath::Min(SlopeLimit/ReturnK,DraftLimit*Water);

                    // A centred difference of a sinusoid retains sin(q)/q
                    // of its slope for a phase advance q per vertex. Restore
                    // the lost radial part of this returning crest only.
                    const double K=ReturnK+.00082*Wave;
                    const double Radial=(-2.*SpreadRate*Wave*Rise-K*Band*Peak*FMath::Sin(CrestAngle))/DistanceCm;
                    const double ArmX=At.X-RootSite.X,ArmY=At.Y-RootSite.Y;
                    MissingX+=LostSlope(K*PitchX*ArmX/DistanceCm,Radial*ArmX);
                    MissingY+=LostSlope(K*PitchY*ArmY/DistanceCm,Radial*ArmY);
                }
                ReturnWave(Rise,ReturnK,Band*.16);
                Pigment[i].Y=FMath::Max(Pigment[i].Y,Band);
            } else {
                const double Far=Ring.Radius+Ring.Speed*Ring.Age;
                if(D2>FMath::Square(Far+81.)) continue;
                const double Rel=FMath::Sqrt(D2)-Far;
                // Short waves fan out behind the impact. A footprint
                // displaces a broader patch than a bead of spray.
                const double Fine=1.-FMath::SmoothStep(4.,14.,double(Ring.Radius));
                const double Pulse=FMath::Exp(-Rel*Rel*(.0012+Fine*(Rel>0.?.007:.0019)))*(1.-Ring.Age/1.17);
                const double WaveNumber=.083+Fine*.119;
                const double Slope=FMath::Cos(Rel*WaveNumber);
                ReturnWave(Pulse*Ring.Amplitude*Slope,WaveNumber,
                    Pulse*(.62-.46*Fine)*FMath::Min(1.,Ring.Amplitude/9.));
                Pigment[i].Y=FMath::Max(Pigment[i].Y,Fine*Pulse*FMath::Max(0.,Slope));
            }
        }
        if(Lace>0.&&PositiveLift>0.&&CombinedLift>0.) {
            if(CombinedLift<PositiveLift) Lace*=FMath::Square(CombinedLift/PositiveLift);
            Foam+=(1.-Foam)*Lace/(1.+Lace);
        }
        P[i]=At;
        // SheetWater subtracts the carried distance from this footprint.
        // The short waves have already displaced At. Adding their phase
        // again would move the foam even after the current stops.
        UV[i]=FVector2D(At.X,At.Y)*.0026;
        auto Flow=[](float Flux) {return uint8(FMath::Clamp(128.f+Flux*FilmCode,1.f,255.f)+.5f);};
        float Coverage=FMath::Clamp(Water*.45f,0.f,1.f)*(1.f-FMath::SmoothStep(.19f,.56f,Solid));
        if(Solid>0.f&&Coverage>0.f) {
            const int Owner=CellAt(Origin+At);
            if(Owner>=0&&Wall(Owner)) Coverage=0.f;
        }
        // A trough draws the film back. Opposing crests cancel their
        // motion even as the surface rises. Bound the total by breaking
        // steepness and depth, without adding a second bulk impulse.
        const double Share=OrbitBudget>1.?1./OrbitBudget:1.;
        // SheetWater samples its large bubbles at UV0 minus UV3.
        // Share the wake limit with the local film velocity in G/B.
        const double BowShare=BowDemand*Share>1.?1./BowDemand:Share;
        FoamTravel[i]=(FVector2D(SwellTravel)+SwellOffset*Share+BowShift*BowShare)*.0026;
        Colors[i]=FColor(FMath::Clamp(Foam,0.,1.)*255,Flow(float(U+OrbitX*Share)),Flow(float(W+OrbitY*Share)),Coverage*255);
        if(!WakeLift.IsEmpty()&&Colors[i].A) WakeLift[i]=FVector3f(float(CombinedLift),float(MissingX),float(MissingY));
    };
    // Freeze every descending tip against the unpressed surface. SurfaceZ
    // tests the central square and its eight neighbours, at most 16 vertices.
    // Preview the same entries in CatchCrests order without changing the pool.
    TArray<float> LandingAir;
    TArray<FBow> LandingBows;
    int Added=0;
    if(Froth.Num()==Cells) for(int k=Breakers.Num()-1;k>=0;--k) {
        auto& Lip=Breakers[k];
        Lip.PendingDepth=-1.f;
        if(Lip.FallDt<=0.f||Lip.StartGap<0.) continue;
        V Tip=Lip.TipAt(Lip.Age,Gravity);
        const int Cell=CellAt(Tip);
        if(RunoutFraction(Cell)<=0.f) continue;
        const auto Square=SurfaceSquare(*this,Tip-Origin,Cell);
        for(int y=FMath::Max(0,Square.Y-1);y<=Square.Y+2&&y<MeshBounds.Height();++y)
        for(int x=FMath::Max(0,Square.X-1);x<=Square.X+2&&x<Row;++x) Waterline(y*Row+x);
        if(CoveredTip(Lip,Tip)<0) continue;
        const auto Hit=CrestEntry(*this,Lip,Tip,Cell,Lip.FallDt);
        const int Seat=Hit.IsSet()?Hit->Seat:Cell;
        const float Fraction=Lip.ReturnedAir(Seat);
        if(Fraction>Froth[Seat]) {
            if(LandingAir.IsEmpty()) LandingAir=Froth;
            LandingAir[Seat]=FMath::Max(LandingAir[Seat],Fraction);
        }
        if(Hit.IsSet()&&Hit->Down>0.) {
            if(LandingBows.IsEmpty()) {
                LandingBows.Reserve(Bows.Num()+2*Breakers.Num());
                LandingBows.Append(Bows);
            }
            EntryWaves(LandingBows,*Hit,EntryPress(Lip,*Hit,Gravity),Lip.FallDt);
            Added+=2;
        }
    }
    if(!LandingAir.IsEmpty()) WaterAir=LandingAir.GetData();
    if(!LandingBows.IsEmpty()) {
        WaterBows=LandingBows.GetData();
        if(SpinCache.IsEmpty()) SpinCache.Init(DBL_MAX,Cells);
        int From=Bows.Num();
        // A join can move a previously indexed front. Replace its old
        // footprint as well, so no tile sees both versions of the wave.
        if(LandingBows.Num()!=From+Added) {
            for(auto& Patch:Patches) {Patch.Hulls.Reset();Patch.Wakes.Reset();}
            Tracks.Reset();
            From=0;
        }
        for(int k=From;k<LandingBows.Num();++k) IndexWake(k);
    }
    if(!Bows.IsEmpty()||!LandingBows.IsEmpty()||!Rings.IsEmpty()) WakeLift.SetNumZeroed(Count);
    ParallelFor(TEXT("Waterline"),Count,512,Waterline);
    PrintCrests(Breached);
    // Planar coordinates stretch a metre of bubbles over the entire
    // exposed face of a tall breach. Unroll steep segments from the
    // toe towards the high side. Let each offset relax gradually on
    // the plateau so the low water downstream keeps its own texture.
    const double Relief=FMath::SmoothStep(Width,3.f*Width,Deepest);
    if(Relief>0.) {
        const int Rows=MeshBounds.Height();
        ParallelFor(TEXT("WaterGrain"),Row+Rows,16,[this,Row,Rows,Relief](int Lane) {
            // Each scan owns a distinct scalar coordinate.
            const int Axis=Lane>=Rows;
            const int First=Axis?Lane-Rows:Lane*Row,Step=Axis?Row:1,Length=Axis?Rows:Row;
            // The backward pass also finds the first and last possible
            // launches for the other direction. A dry lane or a
            // lane below 45 degrees needs no forward scan. A dry gap
            // still kills the carried offset on either pass.
            int FirstRise=Length-1,LastRise=0;
            for(int Sign:{-1,1}) {
                const int BeginAt=Sign<0?Length-1:FirstRise,StopAt=Sign<0?0:Length-1;
                int i=First+Step*BeginAt;
                double Carry=0.;
                for(int n=BeginAt;n!=StopAt;n+=Sign) {
                    if(Sign>0&&n>=LastRise&&Carry==0.) break;
                    const int j=i;
                    i+=Sign*Step;
                    if(!Colors[i].A||!Colors[j].A) {Carry=0.;continue;}
                    const double Run=FMath::Abs(P[i][Axis]-P[j][Axis]);
                    const double Rise=P[i].Z-P[j].Z;
                    if(Sign<0&&Rise<-Run) {
                        FirstRise=n-1;
                        LastRise=FMath::Max(LastRise,n);
                    }
                    if(Rise>Run) {
                        const double Arc=FMath::Sqrt(Run*Run+Rise*Rise);
                        // Below the full lift a ripple must still let the
                        // preceding offset relax. Otherwise crossing 45°
                        // switches off the entire horizontal return in
                        // one sample, even for an infinitesimal rise.
                        const double Extra=.46*(Arc-UE_DOUBLE_SQRT_2*Run);
                        const double Release=FMath::Max(.0,.24*Run-Extra);
                        Carry=FMath::Min(3.*Width,FMath::Max(.0,Carry-Release)+Extra);
                    } else if(Carry==0.) continue;
                    else Carry=FMath::Max(.0,Carry-.24*Run);
                    UV[i][Axis]+=Sign*Carry*(Relief*.0026);
                }
            }
        });
    }
    const double Shaped=FPlatformTime::Seconds();
    // UE copies a complete procedural vertex buffer for each render
    // command. Keep those copies below the large-allocation boundary
    // where possible. After the nozzle has drained, its section is
    // free for the next band of bulk water, below all foam overlays.
    constexpr int BulkLimit=4*1024*1024/sizeof(FProcMeshVertex);
    const int BottomRow=MeshBounds.Height()-1;
    const bool Split=Count>BulkLimit&&Remaining<=0.f&&!JetActive;
    const int Middle=Split?FMath::Min(BottomRow/2,BulkLimit/Row-1):BottomRow;
    const int Seam=Middle*Row;
    auto* Bulk=Sheet->GetProcMeshSection(0);
    auto* TailBand=Split?Sheet->GetProcMeshSection(1):nullptr;
    const bool Rebuild=Resize||!Bulk||Bulk->ProcVertexBuffer.Num()!=Seam+Row||
        (Split&&(!TailBand||TailBand->ProcVertexBuffer.Num()!=Count-Seam));
    // On a stable grid, publish the attributes straight into the
    // game-thread sections. No component calls until the workers join.
    FProcMeshVertex* Bands[2]{};
    TArray<FProcMeshTangent> Tangents[2];
    TArray<FVector2D> WakeChannels[2];
    if(Rebuild) {
        Tangents[0].SetNumUninitialized(Seam+Row);
        if(Split) Tangents[1].SetNumUninitialized(Count-Seam);
        if(!WakeLift.IsEmpty()) {
            WakeChannels[0].SetNumUninitialized(Seam+Row);
            if(Split) WakeChannels[1].SetNumUninitialized(Count-Seam);
        }
    } else {
        Bands[0]=Bulk->ProcVertexBuffer.GetData();
        if(Split) Bands[1]=TailBand->ProcVertexBuffer.GetData();
    }
    // Each slope worker owns the same vertex in the film. On the shared
    // row it writes both copies, keeping the tangent frame continuous.
    ParallelFor(TEXT("WaterSlope"),Count,1024,[this,Row,Count,Seam,Split,Breached,&Wall,&Tangents,&Bands,&WakeLift,&WakeChannels](int i) {
        if(!Colors[i].A) {
            Normals[i]=Up;
            // A sealed corner can borrow height from a different pool.
            // Keep its fade within the range of wet vertices sharing a
            // triangle here. Only this worker writes its dry Z. Shore
            // below reads dry X and Y and takes Z from wet knots only.
            const int Owner=P[i].Z==BareSheet?INDEX_NONE:CellAt(Origin+P[i]);
            if(Owner>=0&&Wall(Owner)) {
                const int x=i%Row,y=i/Row;
                double Low=DBL_MAX,High=-DBL_MAX;
                // Both triangles use the even corners for their diagonal.
                for(int dy=-1;dy<=1;++dy) for(int dx=-1;dx<=1;++dx) {
                    if((dx&&dy&&((x+y)&1))||x+dx<0||x+dx>=Row) continue;
                    const int j=i+dy*Row+dx;
                    if(j<0||j>=Count||!Colors[j].A) continue;
                    Low=FMath::Min(Low,P[j].Z);
                    High=FMath::Max(High,P[j].Z);
                }
                if(Low<=High) P[i].Z=FMath::Clamp(P[i].Z,Low,High);
            }
        } else {
            // A dry knot may sit below the road. Continue the last wet
            // tangent to the bank without adding curvature or wet area.
            auto Shore=[&](int k,int Opposite) -> V {
                if(Colors[k].A) return P[k];
                if(Colors[Opposite].A) return P[i]*2.-P[Opposite];
                return V(P[k].X,P[k].Y,P[i].Z);
            };
            const int WestIndex=i%Row?i-1:i,EastIndex=i%Row==Row-1?i:i+1;
            const int SouthIndex=i<Row?i:i-Row,NorthIndex=i>=Count-Row?i:i+Row;
            const V West=Shore(WestIndex,EastIndex),East=Shore(EastIndex,WestIndex);
            const V Low=Shore(SouthIndex,NorthIndex),High=Shore(NorthIndex,SouthIndex);
            const V X=East-West,Y=High-Low;
            const V Normal=(X^Y).GetSafeNormal(1.e-6,Up);
            Normals[i]=Normal;
            double Bend=(4.*P[i].Z-East.Z-West.Z-High.Z-Low.Z)/FMath::Max(1.,X.Size2D()+Y.Size2D());
            // On a steep breach, plan distance foreshortens the run.
            // A small turn looks like an overturning crest. Measure
            // displacement across the local tangent and use the actual
            // span of the surface as the slope approaches vertical.
            if(Breached&&Normal.Z<.8&&FMath::Max(FMath::Abs(P[i].X),FMath::Abs(P[i].Y))<8.*Width) {
                const V Sag=P[i]*4.-East-West-High-Low;
                const double Turn=(Sag|Normal)/FMath::Max(1.,X.Size()+Y.Size());
                Bend=FMath::Lerp(Turn,Bend,FMath::SmoothStep(.5,.8,Normal.Z));
            }
            const double White=154.*FMath::Clamp(1.-Normal.Z,0.,1.)*FMath::SmoothStep(.013,.23,Bend);
            if(White>=1.) {
                // A convex lip sheds its film when the downward turn
                // would need more normal acceleration than gravity.
                // Compare u^2 * curvature to g.n along the falling face.
                // Measure the turn along the falling face. A convex
                // cross-section alone cannot separate the film.
                // Use the hydraulic grade to decide which way a lip
                // spills. A short ripple crossing a ledge may turn the
                // shading normal without moving water over the edge.
                const auto& Col=MeshX.Detail[MeshBounds.Min.X+i%Row];
                const auto& Line=MeshY.Detail[MeshBounds.Min.Y+i/Row];
                const int ix=Col.Cell+int(Col.Fraction>=.5f),iy=Line.Cell+int(Line.Fraction>=.5f);
                const int Centre=iy*N+ix;
                auto Grade=[&](int Axis,int Step) {
                    const int a=Axis>0&&H[Centre-Step]>=1.f?Centre-Step:Centre;
                    const int b=Axis<N-1&&H[Centre+Step]>=1.f?Centre+Step:Centre;
                    if(a==b) return .0;
                    const double Span=Channel.Position[Axis+int(b!=Centre)]-Channel.Position[Axis-int(a!=Centre)];
                    return (double(Bed[a])+H[a]-Bed[b]-H[b])/Span;
                };
                const V Slope(Grade(ix,1),Grade(iy,N),0.);
                const V Downface=Slope.IsNearlyZero()?V(Normal.X,Normal.Y,0.):Slope;
                const double DownRate=(Colors[i].G-128)*Downface.X+(Colors[i].B-128)*Downface.Y;
                if(DownRate>0.) {
                    // Resolve the grade in the two displaced grid spans.
                    // Keep the determinant and grade length on the gravity
                    // side so even a nearly vertical sheet needs no divide.
                    const double AlongX=Downface.X*Y.Y-Downface.Y*Y.X;
                    const double AlongY=Downface.Y*X.X-Downface.X*X.Y;
                    const double AcrossXY=AlongX*AlongY;
                    const double TurnX=((2.*P[i]-East-West)|Normal);
                    const double TurnY=((2.*P[i]-High-Low)|Normal);
                    double Turn=FMath::Square(AlongX)*TurnX+FMath::Square(AlongY)*TurnY;
                    if(AcrossXY!=0.&&WestIndex!=i&&EastIndex!=i&&SouthIndex!=i&&NorthIndex!=i&&
                       Colors[WestIndex].A&&Colors[EastIndex].A&&Colors[SouthIndex].A&&Colors[NorthIndex].A) {
                        // One wet diagonal supplies the mixed derivative.
                        const int Diagonal=AcrossXY>0.?Row+1:Row-1;
                        if(Colors[i-Diagonal].A&&Colors[i+Diagonal].A) {
                            const double Joint=((2.*P[i]-P[i-Diagonal]-P[i+Diagonal])|Normal);
                            Turn+=FMath::Abs(AcrossXY)*(Joint-TurnX-TurnY);
                        }
                    }
                    const double Demand=4.*FMath::Square(DownRate)*Turn;
                    const double Weight=FMath::Max(.0,Gravity*Normal.Z)*
                        FMath::Square(FilmCode*(X.X*Y.Y-X.Y*Y.X)*Downface.SizeSquared2D());
                    if(Demand>Weight) {
                        // This last crest shares the film with the air
                        // carried from upstream and the returning wake.
                        const double Bare=(255.-Colors[i].R)/255.;
                        Colors[i].R=uint8(Colors[i].R+Bare*White*(1.-Weight/Demand));
                    }
                }
            }
            if(!WakeLift.IsEmpty()) {
                const auto& ReturnSlope=WakeLift[i];
                if(ReturnSlope.Y!=0.f||ReturnSlope.Z!=0.f)
                    Normals[i]=(Normal-V(ReturnSlope.Y,ReturnSlope.Z,0.)*Normal.Z).GetSafeNormal(1.e-6,Normal);
            }
        }
        // Intersect the tangent plane with a row of constant Y so
        // ripples follow the falling water even on a steep face.
        const V& Slope=Normals[i];
        const V Along=V(Slope.Z,0.,-Slope.X).GetSafeNormal(1.e-10,V::ForwardVector);
        // UV2.x belongs to the spray column. UV2.y is the net lift
        // in cm, including cancellation by returning water.
        const FVector2D SignedWake(0.,WakeLift.IsEmpty()?0.:WakeLift[i].X);
        auto WriteSlope=[&](int Section,int Vertex) {
            if(auto* Buffer=Bands[Section]) {
                auto& Node=Buffer[Vertex];
                Node.Normal=Slope;
                Node.Tangent=FProcMeshTangent(Along,false);
                Node.UV0=UV[i];
                Node.UV1=Pigment[i];
                Node.UV2=SignedWake;
                Node.UV3=FoamTravel[i];
                Node.Color=Colors[i];
            } else {
                Tangents[Section][Vertex]=FProcMeshTangent(Along,false);
                if(!WakeLift.IsEmpty()) WakeChannels[Section][Vertex]=SignedWake;
            }
        };
        if(i<Seam+Row) WriteSlope(0,i);
        if(Split&&i>=Seam) WriteSlope(1,i-Seam);
    });
    const double Slopes=FPlatformTime::Seconds();
    auto SubmitBand=[&](int Section,int From,int To,const TArray<V>& Positions,
        const TArray<V>& SlopesIn,const TArray<FVector2D>& Texture,const TArray<FVector2D>& Film,
        const TArray<FVector2D>& Travel,const TArray<FColor>& Ink) {
        const auto& FilmTangents=Tangents[Section];
        if(Rebuild) {
            Faces.Reset(6*(Row-1)*(To-From));
            for(int y=From+1;y<=To;y++) for(int x=1;x<Row;x++) {
                const int k=x+(y-From)*Row;
                if((x+y)%2) Faces.Append({k-Row-1,k-1,k-Row,k-Row,k-1,k});
                else Faces.Append({k-Row-1,k-1,k,k-Row-1,k,k-Row});
            }
            if(Section) Sheet->SetMaterial(Section,Sheet->GetMaterial(0));
            Sheet->CreateMeshSection(Section,Positions,Faces,SlopesIn,Texture,Film,WakeChannels[Section],Travel,Ink,FilmTangents,false);
        } else {
            // UpdateMeshSection keeps attributes whose arrays are empty.
            // Supplying positions still refreshes bounds and the render copy.
            Sheet->UpdateMeshSection(Section,Positions,{},{},{},{});
        }
    };
    if(!Split) SubmitBand(0,0,BottomRow,P,Normals,UV,Pigment,FoamTravel,Colors);
    else {
        // Both uploads include the exact same middle row. Split only
        // the index range. Keep the full mesh for contact queries.
        TArray<V> Positions,SlopesIn;
        TArray<FVector2D> Texture,Film,Travel;
        TArray<FColor> Ink;
        for(int Section=0;Section<2;++Section) {
            const int From=Section?Middle:0,To=Section?BottomRow:Middle;
            auto Copy=[&](auto& Dest,const auto& Src) {
                const int Size=(To-From+1)*Row;
                Dest.Reset(Size);
                Dest.Append(Src.GetData()+From*Row,Size);
            };
            Copy(Positions,P);
            if(Rebuild) {
                Copy(SlopesIn,Normals);Copy(Texture,UV);
                Copy(Film,Pigment);Copy(Travel,FoamTravel);Copy(Ink,Colors);
            }
            SubmitBand(Section,From,To,Positions,SlopesIn,Texture,Film,Travel,Ink);
        }
    }
    const double Submit=FPlatformTime::Seconds();
    const bool Timing=S.SurgeRun&&S.ProfileRun;
    Jet();
    const double Nozzle=Timing?FPlatformTime::Seconds():0.;
    DrawBreakers(S.Camera);
    const double BreakEnd=Timing?FPlatformTime::Seconds():0.;
    DrawFront(S);
    const double Advanced=Timing?FPlatformTime::Seconds():0.;
    DrawCrowns();
    const double Crowns=Timing?FPlatformTime::Seconds():0.;
    if(S.SurgeRun) {
        const V Body=S.Player.Pos();
        const int WetCell=CellAt(Body);
        if(WetCell>=0) UE_LOG(LogTemp,Display,
            TEXT("Immersion %d centre %.1f bed %.1f solver %.1f surface %.1f depth %.1f buoyant %.1f"),
            S.Frame-48,Body.Z,Bed[WetCell],Bed[WetCell]+H[WetCell],SurfaceZ(Body-Origin,WetCell),H[WetCell],
            ImmersionDepth(Body,S.Player.Radius()));
    }
    if(S.SurgeRun||S.FloodRun) UE_LOG(LogTemp,Display,
        TEXT("Water draw %d shape %.4f slope %.4f submit %.4f fronts %.4f vertices %d rings %d spray %d hulls %d lips %d"),
        S.Frame-48,(Shaped-Begin)*1000.,(Slopes-Shaped)*1000.,(Submit-Slopes)*1000.,
        (FPlatformTime::Seconds()-Submit)*1000.,Count,Rings.Num(),Sprays.Num(),Bows.Num(),Breakers.Num());
    if(Timing) UE_LOG(LogTemp,Display,TEXT("Water fronts %d nozzle %.4f breaks %.4f edge %.4f crowns %.4f"),
        S.Frame-48,(Nozzle-Submit)*1000.,(BreakEnd-Nozzle)*1000.,(Advanced-BreakEnd)*1000.,(Crowns-Advanced)*1000.);
    if(S.SurgeRun&&!S.ProfileRun&&S.Frame%9==0) {
        // Count only quads with a nonzero corner. A transparent
        // neighbour remains necessary at the edge of a visible cell.
        int Wet=0,Quads=0,Blocks=0;
        for(const auto& Ink:Colors) if(Ink.A) ++Wet;
        constexpr int Chunk=12;
        for(int y=0;y<MeshBounds.Height()-1;y+=Chunk) for(int x=0;x<Row-1;x+=Chunk) {
            const int Before=Quads;
            for(int j=y;j<FMath::Min(y+Chunk,MeshBounds.Height()-1);++j)
            for(int a=x;a<FMath::Min(x+Chunk,Row-1);++a) {
                const int v=j*Row+a;
                if(Colors[v].A||Colors[v+1].A||Colors[v+Row].A||Colors[v+Row+1].A) ++Quads;
            }
            if(Quads>Before) ++Blocks;
        }
        UE_LOG(LogTemp,Display,TEXT("Water upload %d index %.4f deform %.4f submit %.4f vertices %d wet %d quads %d tiled %d"),
            S.Frame-48,(Indexed-Begin)*1000.,(Shaped-Indexed)*1000.,(Submit-Slopes)*1000.,Count,Wet,Quads,Blocks*(Chunk+1)*(Chunk+1));
    }
    if(S.SurgeRun&&!S.ProfileRun&&Seconds<3.41&&((S.Frame-48)%3==1)) {
        // Audit the actual triangles above the displaced sheet. This
        // is the geometric area weighted by vertex alpha, before
        // texture, lighting, occlusion and additional material opacity.
        for(int Layer:{2,3}) {
            if(Layer==2?!BreakersActive:!FrontActive) continue;
            const auto* MeshLayer=Sheet->GetProcMeshSection(Layer);
            if(!MeshLayer) continue;
            const auto& Points=MeshLayer->ProcVertexBuffer;
            const auto& Triangles=MeshLayer->ProcIndexBuffer;
            double Area=0.,Exposed=0.,Moment=0.,High=0.,OverDry=0.,Facing=0.;
            for(int j=0;j+2<Triangles.Num();j+=3) {
                const auto& A=Points[Triangles[j]];
                const auto& B=Points[Triangles[j+1]];
                const auto& C=Points[Triangles[j+2]];
                const int Ink=A.Color.A+B.Color.A+C.Color.A;
                if(!Ink) continue;
                const V Centroid=(A.Position+B.Position+C.Position)/3.;
                const int Cell=CellAt(Origin+Centroid);
                if(Cell<0) continue;
                const V PatchArea=((B.Position-A.Position)^(C.Position-A.Position))*(Ink/(6.*255.*10000.));
                const double Weight=PatchArea.Size();
                Area+=Weight;
                const double Lift=Centroid.Z-SurfaceZ(Centroid,Cell);
                if(Lift<=0.) continue;
                Exposed+=Weight;
                Moment+=Lift*Weight;
                Facing+=FMath::Abs(PatchArea|(S.Camera-Origin-Centroid).GetSafeNormal());
                if(Lift>31.) High+=Weight;
                if(H[Cell]<.04f) OverDry+=Weight;
            }
            UE_LOG(LogTemp,Display,TEXT("Water lift %d layer %d area %.4f exposed %.4f mean %.2f high %.4f dry %.4f facing %.4f"),
                S.Frame-48,Layer,Area,Exposed,Moment/FMath::Max(1.e-7,Exposed),High,OverDry,Facing);
        }
    }
    if(S.SurgeRun&&!S.ProfileRun&&S.Frame>=96&&S.Frame<=104&&(S.Frame%4)==0&&
        FParse::Param(FCommandLine::Get(),TEXT("WaterSight"))) {
        for(int y=-7;y<=-2;y++) for(int x=-2;x<=7;x++) {
            const int k=Source+x+y*N;
            const double R=V::Dist2D(AtCell(k),Origin);
            if(R<310.||R>725.) continue;
            UE_LOG(LogTemp,Display,TEXT("Water rim %d cell %d %d bed %.1f depth %.2f opening %.3f speed %.1f %.1f"),
                S.Frame-48,x,y,double(Bed[k]),double(H[k]),Aperture.IsEmpty()?1.:double(Aperture[k]),
                double(Qx[k]/FMath::Max(1.f,H[k])),double(Qy[k]/FMath::Max(1.f,H[k])));
        }
    }
    if(S.SurgeRun&&Seconds<3.41&&((S.Frame-48)%3==1)) {
        double Inside=0.,Rim=0.,Blocked=0.,Open=0.;
        int FacesOpen=0;
        for(int y=-7;y<=7;y++) for(int x=-7;x<=7;x++) {
            const int k=Source+x+y*N;
            const double R=V::Dist2D(AtCell(k),Origin);
            const double M=H[k]*Width*Width*1.e-6;
            if(R<=523.) Inside+=M;
            else if(R<653.) {
                Rim+=M;
                if(Bed[k]>=1499.) Blocked+=M;
                else {
                    Open+=Aperture.IsEmpty()?1.:Aperture[k];
                    ++FacesOpen;
                }
            }
        }
        const double Whole=Volume()*1.e-6;
        UE_LOG(LogTemp,Display,TEXT("Tank flow %d at %.3f total %.3f inside %.2f rim %.2f outside %.2f blocked %.3f open %.2f/%d line %.1f %.1f %.1f %.1f %.1f %.1f"),
            S.Frame-48,Seconds,Whole,Inside,Rim,Whole-Inside-Rim,Blocked,Open,FacesOpen,
            H[Source],H[Source+4],H[Source+5],H[Source+6],H[Source+7],H[Source+8]);
        int Peak=0;
        for(int i=1;i<Count;i++) if(Colors[i].A&&P[i].SizeSquared2D()>675.*675.&&
            (!Peak||P[i].Z>P[Peak].Z)) Peak=i;
        if(Peak) {
            const int k=CellAt(Origin+P[Peak]);
            if(k>=0) UE_LOG(LogTemp,Display,TEXT("Tank peak %d at %s bed %.2f depth %.2f speed %.0f"),
                S.Frame-48,*P[Peak].ToCompactString(),Bed[k],H[k],FMath::Sqrt(Qx[k]*Qx[k]+Qy[k]*Qy[k])/FMath::Max(.1f,H[k]));
        }
    }
}

namespace {
// All strands respond to a common pressure fluctuation at the rupture.
// Sample launch time so a pulse travels up the plume as it separates.
constexpr int Streams=8;
constexpr double SprayDrag=.65;
V OutletVelocity(int Strand,double Release,double Head)
{
    const double Phase=Strand*2.399963;
    const double Chop=FMath::Sin(12.3*Release+1.7*Strand);
    const double Surge=FMath::Cos(6.7*Release)+.52*FMath::Cos(17.1*Release);
    const double Angle=Phase+.32*Chop+.17*FMath::Cos(18.9*Release+Phase);
    const V Out(FMath::Cos(Angle),FMath::Sin(Angle),0);
    const double Fan=104.+64*FMath::Cos(3.2*Strand)+58*Chop-32*Surge;
    const V Tilt(66*FMath::Sin(4.3*Release),41*FMath::Cos(5.2*Release),0);
    return Head*(Tilt+Out*Fan+Up*(680.+142.*Surge+104*Chop));
}

struct FJetSection {
    V Position,Velocity;
    double Radius,Neck,Collar,Burst;
};

// Sample the same streamline for the continuous film and the drops
// leaving its rim. Sample time is measured since the pipe broke.
FJetSection StreamAt(int k,double Seconds,double T,double Age,double Head,double Gravity,double Outlet)
{
    const double A=k*2.399963;
    const V R(FMath::Cos(A),FMath::Sin(A),0);
    const V Side=Up^R;
    const double Release=Seconds-T;
    const double Burst=Release*16+7*k;
    const V LaunchSpeed=OutletVelocity(k,Release,Head);
    // Integrate drag and gravity up to this parcel's age.
    const double Travel=(1.-FMath::Exp(-SprayDrag*T))/SprayDrag;
    // The broken flange deflects the lowest part of each
    // stream along a different section of its torn rim.
    const double Collar=1.-FMath::SmoothStep(.0,.078,T);
    const double Flare=9.6+5.7*FMath::Sin(3.*A+Release*5.7)+4.2*FMath::Cos(1.7*Burst);
    const V Center=Up*(Outlet+Gravity*(Travel-T)/SprayDrag)+
        R*(6.+Flare*Collar)+Side*(Collar*4.8*FMath::Sin(Burst))+LaunchSpeed*Travel;
    const double Fold=FMath::Sin(1.81*Burst)+.49*FMath::Sin(4.57*Burst+2.7*k);
    // Keep the stem continuous until the water has left the
    // flange. Downstream, wind and variations in pressure tear
    // thin edges from the continuous sheet before it atomises.
    const double Neck=(1.-FMath::SmoothStep(.41,1.,Age))*
        FMath::SmoothStep(-1.23,.25,Fold+2.05-3.67*Age);
    const double Size=(4.2+8.7*Age+3.1*Collar)*(1.+.24*Fold)*Neck;
    const V Velocity=LaunchSpeed*(1.-SprayDrag*Travel)-Up*Gravity*Travel;
    return {Center,Velocity,Size,Neck,Collar,Burst};
}
}

void FFlood::Jet()
{
    if(Remaining<=0) {
        if(JetActive) Sheet->ClearMeshSection(1);
        JetActive=false;
        return;
    }
    const bool Create=!JetActive;
    JetActive=true;
    TArray<V> Points,JetNormals;
    TArray<FColor> Tint;
    TArray<FVector2D> ST;
    TArray<int32> Index;
    constexpr int Strips=12,JetRings=43;
    const double Outlet=Bed[Source]-Origin.Z-2.;
    const double Head=FMath::Sqrt(HeadRatio());
    for(int k=0;k<Streams;k++) {
        const double A=k*2.399963;
        const V R(FMath::Cos(A),FMath::Sin(A),0);
        const V Side=Up^R;
        const double Reach=FMath::Min(.415,622.*Head/double(Gravity));
        for(int j=0;j<JetRings;j++) {
            const double T=double(j)/(JetRings-1)*FMath::Min(Reach,double(Seconds));
            const double Age=T/FMath::Max(.001,Reach);
            const double Release=Seconds-T;
            const auto [Center,Velocity,Size,Neck,Collar,Burst]=StreamAt(k,Seconds,T,Age,Head,Gravity,Outlet);
            const V Axis=Velocity.GetSafeNormal();
            const V Tangent=(Side^Axis).GetSafeNormal();
            for(int s=0;s<Strips;s++) {
                V Normal=Side*FMath::Cos(2*PI*s/Strips)+Tangent*FMath::Sin(2*PI*s/Strips);
                const double Ripple=1.+(.43*Age+Collar*.32)*FMath::Sin(Burst*2.37+s*2.73+j*.54);
                const V Veil=Normal+Side*(Normal|Side)*Age*2.17-Tangent*(Normal|Tangent)*Age*.89;
                Points.Add(Center+Veil*Size*Ripple);
                JetNormals.Add(Normal); ST.Emplace(double(s)/Strips+.178*k,-Release*3.);
                // The eight sheets overlap where the pipe is full. Entrained
                // air builds downstream as the outer film tears.
                const double Air=FMath::SmoothStep(.0,.41,Age);
                Tint.Emplace(18.+Air*(52.+93.*Age+34.*FMath::Sin(Burst+s)),128,128,
                    Neck*(43.+79.*Air));
                if(Create&&j) {
                    int X=Points.Num()-1-Strips,Y=X+(s+1==Strips?1-Strips:1);
                    Index.Append({X,X+Strips,Y,Y,X+Strips,Y+Strips});
                }
            }
        }
    }
    // A sheet has a different reflecting normal from the circular
    // stream at the nozzle. Include both its bend and its torn lip.
    for(int k=0;k<Streams;k++) for(int j=0;j<JetRings;j++) for(int s=0;s<Strips;s++) {
        const int Base=(k*JetRings+j)*Strips;
        const int Id=Base+s;
        const V Along=Points[j==JetRings-1?Id:Id+Strips]-Points[j?Id-Strips:Id];
        const V Across=Points[Base+(s+1)%Strips]-Points[Base+(s+Strips-1)%Strips];
        V Surface=(Along^Across).GetSafeNormal(1.e-6,JetNormals[Id]);
        if((Surface|JetNormals[Id])<0.) Surface=-Surface;
        JetNormals[Id]=Surface;
    }
    if(Create) {
        Sheet->CreateMeshSection(1,Points,Index,JetNormals,ST,Tint,{},false);
        // Keep the absorption and angle response of the parent water.
        // Fine spray uses the aerated sheet with its own moving breaks.
        auto* Water=CastChecked<Mat>(Sheet->GetMaterial(0));
        auto* Plume=Mat::Create(Water->Parent,Sheet);
        Plume->CopyParameterOverrides(Water);
        Plume->SetScalarParameterValue(TEXT("CarryFoam"),0.f);
        Plume->SetScalarParameterValue(TEXT("Atomised"),1.f);
        Plume->SetScalarParameterValue(TEXT("Opacity"),.129f);
        Plume->SetScalarParameterValue(TEXT("Bubble"),.86f);
        Plume->SetVectorParameterValue(TEXT("Absorption"),FLinearColor(.031f,.072f,.081f));
        Plume->SetVectorParameterValue(TEXT("Scatter"),FLinearColor(.035f,.055f,.063f));
        Sheet->SetMaterial(1,Plume);
    } else Sheet->UpdateMeshSection(1,Points,JetNormals,ST,Tint,{});
}


// Spray is a sparse tracer of water already present in the sheet. Launch
// from a breaking crest or a fast stream turning against a submerged wall.
void FFlood::Whitewater(FStreet& S,float Dt)
{
    // Rain and returning spray enter the same priority queue below.
    // Attribute the accepted pulses only to the initial contacts and plunging crests.
    TArray<V,TInlineAllocator<8>> Entries;
    if(S.SurgeRun&&!S.ProfileRun) for(const auto& Wave:Landings) Entries.Add(Wave.Point);
    if(!Mist) {
        Mist=S.Component<UInstancedStaticMeshComponent>();
        Mist->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Mist->SetCastShadow(false);
        auto* DropMesh=S.Asset<UStaticMesh>(TEXT("/Game/Street/SprayDrop"));
        // Nanite cannot render the translucent water bead.
        Mist->SetForceDisableNanite(true);
        Mist->SetStaticMesh(DropMesh);
        Mist->SetVisibleInRayTracing(false);
        if(S.SurgeRun||S.FloodRun) UE_LOG(LogTemp,Display,TEXT("Spray drop triangles %d vs dome %d"),
            DropMesh->GetNumTriangles(0),S.Asset<UStaticMesh>(TEXT("/Engine/BasicShapes/Sphere"))->GetNumTriangles(0));
        auto* Bead=Mat::Create(S.Asset<UMaterialInterface>(TEXT("/Game/Street/SprayBead")),Mist);
        // For water at n ~= 4/3, a single interface reflects 1/49.
        // Leave the grazing highlight to the existing Fresnel term.
        constexpr float WaterReflection=1.f/49.f;
        Bead->SetScalarParameterValue(TEXT("Coverage"),2.f*WaterReflection/(1.f+WaterReflection));
        Bead->SetScalarParameterValue(TEXT("Specular"),WaterReflection/.08f);
        Bead->SetScalarParameterValue(TEXT("Rough"),.097f);
        Bead->SetVectorParameterValue(TEXT("Sky"),FLinearColor(.48f,.517f,.55f));
        Mist->SetMaterial(0,Bead);
        Mist->SetAffectDistanceFieldLighting(false);
    }
    const V Wind=S.WindAtStreet();
    const V Focus=S.Player.Body?Flat(S.Player.Pos()-Origin):V::ZeroVector;
    const V Terminal=Wind-Up*(Gravity/SprayDrag);
    auto DriftTime=[](double Time){return (1.-FMath::Exp(-SprayDrag*Time))/SprayDrag;};
    auto FlyBead=[&](FDroplet& A,double Time,double Travel) {
        A.Point+=Terminal*Time+(A.Speed-Terminal)*Travel;
        A.Speed+=(Terminal-A.Speed)*(SprayDrag*Travel);
    };
    const double Travel=DriftTime(Dt);
    for(int k=Sprays.Num()-1;k>=0;k--) {
        auto& A=Sprays[k];
        A.PendingFilm=false;
        FlyBead(A,Dt,Travel);
        int i=CellAt(A.Point);
        if((A.Life-=Dt)<=0||i<0) {Sprays.RemoveAtSwap(k);continue;}
        // A free bead can rise out of a trough or meet an overtaking
        // wave before its apex. Use the same triangle as its release.
        // The rising pressure jet is still fed from below the surface.
        const double Surface=A.Nozzle&&A.Speed.Z>=0.?double(Bed[i]+H[i]):SurfaceZ(A.Point-Origin,i);
        if(A.Point.Z<=Surface) {
            // Returning spray and the smaller parcels of the jet
            // exchange momentum with one shared free surface.
            if(A.Speed.Z<-86.&&H[i]>.47f) {
                // Only the normal component of the falling parcel
                // can lift the receiving sheet. Equate its coupled
                // kinetic energy to the potential energy of the
                // displaced patch. Reentry distributes that work
                // over a 3 x 3 stencil. Doubling a drop's diameter
                // multiplies the available energy by eight.
                const float Age=FMath::Min(Dt,float((A.Point.Z-Surface)/A.Speed.Z));
                const V Here=Flat(A.Point-Origin-A.Speed*Age);
                const double Diameter=DropDiameter(A.Size);
                const double Lift=DropLift(Diameter,A.Speed.Z,Gravity,A.Nozzle);
                const float Crest=float(FMath::Min3(2.4,.51*H[i],Lift));
                if(FMath::Max(FMath::Abs(Here.X),FMath::Abs(Here.Y))>=DetailRadius*Width)
                    ReturnDrop(Here,Crest,Age,Focus);
                else if(Crest>.19f) {
                    Reentry(Here,Crest);
                    if(S.FloodRun&&!A.Nozzle) UE_LOG(LogTemp,Display,TEXT("Spray reentry %.3f radius %.2f crest %.2f wave speed %.1f at %s"),
                        Seconds,A.Size,Crest,FMath::Sqrt(Gravity*FMath::Min(H[i],3.f*PitchCm)),*Here.ToCompactString());
                }
            }
            if(A.Nozzle&&A.Speed.Z<-137.&&H[i]>.7&&A.Size>3.1) {
                // Drops rebound independently. Limit only the waves the
                // water mesh can resolve, even in a dense shower.
                // The returning column does less work on a film
                // shallower than the drop. Keep the energy difference
                // between glancing droplets and heavy direct impacts.
                const float DepthRatio=FMath::Min(1.f,H[i]/A.Size);
                // A glancing impact spends part of its impulse moving the
                // sheet sideways. Use the crossing time within this step.
                const float Age=FMath::Min(Dt,float((A.Point.Z-Surface)/A.Speed.Z));
                const V Entry=Flat(A.Point-Origin-A.Speed*Age);
                // A half pitch keeps the crossing in a quad touching
                // the observed column. Line falls back to this column
                // if any donor is dry or sealed, even on a diagonal.
                const V Sample=Flat(A.Speed).GetAbsMax()*Age<=.5*Width?Entry:A.Point-Origin;
                const V Carrier=FWaterQuad(i,Sample).Line(*this,i).Current;
                const V Slip=A.Speed-Carrier;
                const float Incidence=float(-Slip.Z/Slip.Size());
                const float Launch=float(-A.Speed.Z)*FMath::Min(.46f,.079f*A.Size)*
                    (.46f+.54f*FMath::Sqrt(DepthRatio))*Incidence;
                const V Drift=Carrier+Flat(Slip)*.12;
                const float Crest=FMath::Clamp(float(-A.Speed.Z*A.Size*.0011),.6f,3.8f);
                // The thicker the returning film, the more water
                // the incoming drop has to accelerate with it.
                const float Drag=1.f+.29f*FMath::Square(Launch/217.f)*
                    FMath::Clamp(H[i]/A.Size,.65f,2.1f);
                Landings.Add_GetRef({Entry+Drift*Age,Drift,Age,A.Size,Crest,
                    FMath::Sqrt(Gravity*FMath::Max(4.f,H[i])),Launch/FMath::Sqrt(Drag)}).JetSlip=Drift-Carrier;
                // One generation of rebound spray loses most of the incident speed.
                A.Speed=Carrier+Slip*.31-Up*(Slip.Z*.61);
                A.Point.Z=Surface+.35;
                A.Nozzle=false;
                A.Life=float(.21+2.*A.Speed.Z/Gravity);
                A.Size*=.71f;
            } else {
                Sprays.RemoveAtSwap(k);
            }
        }
    }
    // Resolve the most energetic independent impacts first. An existing
    // crest can occlude a landing at its own foot, never a distant one.
    // Keep room for the incoming shower as older waves drain out.
    Landings.Sort([](const FRing& A,const FRing& B) {
        return FMath::Square(A.Ejection)*FMath::Square(A.Radius)*A.Radius>FMath::Square(B.Ejection)*FMath::Square(B.Radius)*B.Radius;
    });
    // Spend the available surface detail on independent jets. Give
    // dense showers a continuous stream of arrivals instead of paired
    // bursts on a fixed timer. Count the lips still above the water.
    int Active=0,Newborn=0;
    for(const auto& Wave:Rings) if(Wave.Ejection>0.f) {
        Active+=Wave.Age*Gravity<2.52*Wave.Ejection;
        Newborn+=Wave.Age*Gravity<.43*Wave.Ejection;
    }
    int Slots=FMath::Min3(14-Active,40-Rings.Num(),FMath::Max(0,2-Newborn));
    const int PreviousRings=Rings.Num();
    for(const auto& Pulse:Landings) {
        if(Slots<=0) break;
        const auto EntryLoad=Pulse.Entrain(Pulse.Age,Gravity);
        const V EntryBase=Pulse.Point-EntryLoad.Lag;
        if(Rings.ContainsByPredicate([&](const FRing& Wave){
            if(Wave.Ejection<=0.f||Wave.Age*Gravity>=1.46*Wave.Ejection) return false;
            const auto Load=Wave.Entrain(Wave.Age,Gravity);
            const V Gap=EntryBase-(Wave.Point-Load.Lag);
            return Gap.SizeSquared2D()<FMath::Square(14.+Wave.SupportSeat(Gap)+Pulse.SupportSeat(Gap)+
                (.29*Wave.Ejection+.34*Wave.Speed)*Wave.Age+Load.Reach);
        })) continue;
        Rings.Add(Pulse);
        --Slots;
        if(Entries.Contains(Pulse.Point)) {
            const auto AtApex=Pulse.Entrain(Pulse.Ejection/Gravity,Gravity);
            UE_LOG(LogTemp,Display,TEXT("Rim entry %d radius %.2f lift %.2f cm drift %.1f cm/s at %s slip %.1f cm/s apex lag %.2f shear %.2f cm retained %.3f"),
                S.Frame-48,Pulse.Radius,.5*FMath::Square(Pulse.Ejection)/Gravity,Pulse.Drift.Size(),*Pulse.Point.ToCompactString(),
                Pulse.LaunchSlip.Size(),AtApex.Lag.Size(),AtApex.Reach,AtApex.BaseRate);
        }
        if(S.FloodRun) UE_LOG(LogTemp,Display,TEXT("Impact crown %.3f radius %.2f lift %.1f cm at %s"),
            Seconds,Pulse.Radius,.5*FMath::Square(Pulse.Ejection)/Gravity,*Pulse.Point.ToCompactString());
    }
    Landings.Reset();
    // Each fast jet pinches off once, on the way up. The drops
    // inherit the radial and vertical speed at the instant of release.
    for(int k=0;k<Rings.Num();++k) {
        auto& Wave=Rings[k];
        if(Wave.Ejection<=0.f||Wave.ReleasedTips) continue;
        const double Shed=Wave.PinchTime(Gravity);
        // Hock crossings arrive after physics with a partial step
        // already elapsed. On first admission pinch can precede this
        // whole water step. Existing waves have had their chance.
        const double Flight=Wave.Age-Shed;
        if(Flight<0.||Flight>=.56f||(k<PreviousRings&&Wave.Age-Dt>=Shed)) continue;
        const double BeadTravel=DriftTime(Flight);
        const auto Load=Wave.Entrain(Shed,Gravity);
        const V Base=Origin+Wave.Point-Load.Lag-Wave.Drift*Flight;
        const double SpreadSpeed=.29*Wave.Ejection+.34*Wave.Speed;
        for(int j=0;j<FRing::TipCount&&Sprays.Num()<ImpactSprayLimit;j++) {
            const auto Tip=Wave.Lip(j*2.*PI/FRing::TipCount);
            if(Tip.Jet<.72) continue;
            const double Vertical=Wave.Ejection*Tip.Height;
            const double Radial=SpreadSpeed*Tip.Footprint();
            const double Edge=Tip.Seat+SpreadSpeed*Shed;
            const V At=Base+Tip.Out*(Edge*Tip.Footprint()+Load.Stretch(Tip));
            const int Cell=CellAt(At);
            if(Cell<0||H[Cell]<.12) continue;
            // At release DrawCrowns still carries the rising jet on
            // the shoulder of a contact wave, or the centre of a ring.
            const V Root=Wave.Upstream.IsZero()?Base:Base+Tip.Out*(Edge*Tip.Footprint(0.));
            const int SeatCell=CellAt(Root);
            if(SeatCell<0||H[SeatCell]<.12) continue;
            const V Lip(At.X,At.Y,SurfaceZ(Root-Origin,SeatCell)+Shed*(Vertical-.5*Gravity*Shed));
            const V Depart=Wave.Drift+Load.ShedCorrection(Tip,Wave.LaunchSlip)+Tip.Out*Radial+Up*(Vertical-Gravity*Shed);
            FDroplet Bead{Lip,Depart,float(.56f-Flight),float(.91+Tip.Ridge*.81)};
            FlyBead(Bead,Flight,BeadTravel);
            const int Now=CellAt(Bead.Point);
            if(Now<0||Bead.Point.Z<=SurfaceZ(Bead.Point-Origin,Now)) continue;
            Sprays.Add(Bead);
            Wave.ReleasedTips|=uint64(1)<<j;
        }
    }
    // Visit the interior once, interleaving distant cells so the first
    // bank cannot consume every slot. Reserve room for body impacts.
    constexpr int Side=N-2, Interior=Side*Side, Stride=5577;
    int OffsetCell=FMath::FloorToInt(Seconds*1303.)%Interior;
    for(int jCell=0;jCell<Interior&&Sprays.Num()<BackgroundSprayLimit;jCell++) {
        const int i=(OffsetCell/Side+1)*N+1+OffsetCell%Side;
        OffsetCell=(OffsetCell+Stride)%Interior;
        if(H[i]<7) continue;
        V Flow=V(Qx[i],Qy[i],0)/H[i];
        double Speed=Flow.Size();
        if(Speed<158) continue;
        V Start=AtCell(i)+Up*(Bed[i]+H[i]+4);
        V Axis=Flow/Speed;
        int Next=CellAt(Start+Axis*Width);
        if(Next<0) continue;
        // A 91 cm probe can still be in the same stretched street
        // cell. Follow the first face in the actual flow direction.
        if(Next==i) {
            const bool AlongX=FMath::Abs(Axis.X)*Channel.Inverse[i%N]>=FMath::Abs(Axis.Y)*Channel.Inverse[i/N];
            Next=i+(AlongX?(Axis.X>0.?1:-1):(Axis.Y>0.?N:-N));
        }
        // A level sheet cannot turn its shared drift into spray.
        // Mixing the two columns at equal area leaves only their
        // closing speed weighted by the receiving depth. A bank
        // arrests the normal part of the current at its face.
        const V FaceRun=Flat(AtCell(Next)-Start);
        const double Drop=Bed[i]+H[i]-Bed[Next]-H[Next];
        const double Rise=-Drop/FaceRun.Size2D();
        const bool Bank=Bed[Next]>=Bed[i]+H[i]||(!Aperture.IsEmpty()&&Aperture[Next]<=0.f);
        const double Closing=Bank?(Axis|Dir(FaceRun)):
            (Speed*H[Next]-Axis.X*Qx[Next]-Axis.Y*Qy[Next])/(Speed*(H[i]+H[Next]));
        const double Turn=FMath::Min(1.,FMath::Max(FMath::Abs(Rise),Closing));
        if(Turn<=UE_DOUBLE_SMALL_NUMBER||S.WeatherNoise.FRand()>Dt*Turn*14.) continue;
        V SprayFlow=Flow*(Rise>.35?-.26:.63);
        double Launch=Speed*Turn;
        // The turning sheet runs partway down the free face before
        // breaking. Convert only that fall into speed. Split the
        // available head between forward throw and vertical lift.
        const double Fall=FMath::Min(.34*Drop,.45*H[i]);
        const double Head=Speed*Speed+2.*Gravity*Fall;
        if(!Bank&&Drop>54.&&Head>Gravity*FMath::Max(1.f,H[Next])) {
            Start+=FaceRun*(Fall/Drop)-Up*Fall;
            Launch=FMath::Sqrt(FMath::Min(.45*Head,2.*Gravity*Drop*.52));
            const V Run=Axis*FMath::Sqrt(Head-Launch*Launch);
            BreakSurface(Start,Run*.42,Run*.58+Up*Launch,Width*.51f);
            SprayFlow=Run*.84;
        }
        // Let spray slide along a bank. Only the incident part turns
        // into lift and backwash. Use the same parcel pool as the crest.
        if(Bank) {
            const V Normal=Dir(FaceRun);
            const double Incident=FMath::Max(0.,V::DotProduct(Flow,Normal));
            SprayFlow=Flow*.78-Normal*(Incident*1.04);
            Launch=Incident;
        }
        for(int j=0;j<(Turn>.52?7:2)&&Sprays.Num()<BackgroundSprayLimit;j++) {
            V Offset=Flat(S.WeatherNoise.VRand())*Width*.41;
            V Kick=SprayFlow+S.WeatherNoise.VRand()*112;
            Kick.Z=Launch*S.WeatherNoise.FRandRange(.22,.91);
            Sprays.Add({Start+Offset,Kick,float(S.WeatherNoise.FRandRange(.25,.78)),float(S.WeatherNoise.FRandRange(1.1,5.7))});
        }
    }
    if(CutFilms.IsEmpty()||!Sheet||P.IsEmpty()) DrawSpray(S);
}

void FFlood::DrawSpray(FStreet& S)
{
    if(!Mist->GetInstanceCount()&&Sprays.IsEmpty()&&CutFilms.IsEmpty()) return;
    const V Wind=S.WindAtStreet();
    TArray<FTransform> Instances;
    Instances.Reserve(FMath::Max(Mist->GetInstanceCount(),Sprays.Num()));
    for(const auto& D:Sprays) {
        // A tracer is a parcel of spray. The broad tip of a falling
        // parcel breaks into fine drops. Its original mass and speed
        // still set the energy of the wave where it hits the pool.
        const double Core=DropDiameter(D.Size);
        double Diameter,Length;
        if(D.Nozzle) {
            const double Fraction=FMath::SmoothStep(-142.,382.,D.Speed.Z);
            Diameter=Core*(.91+.24*Fraction);
            Length=Diameter+FMath::Min(D.Speed.Size()/174.,Diameter*2.7);
        } else {
            // A free parcel rounds off under surface tension. Bound
            // its streak by dynamic air pressure / Laplace pressure,
            // in Pa with velocities and diameters converted from cm.
            const double Air=.5*1.2e-4*(D.Speed-Wind).SizeSquared();
            const double Tension=4.*.072*100./Core;
            const double Aspect=1.+FMath::Min(2.7,Air/Tension);
            Diameter=Core/FMath::Pow(Aspect,1./3.);
            Length=Diameter*Aspect;
        }
        const double Life=FMath::Min(1.f,D.Life*9)*.01;
        const FQuat Angle=FRotationMatrix::MakeFromZ(D.Speed).ToQuat();
        Instances.Emplace(Angle,D.Point,V(Diameter,Diameter,Length)*Life);
    }
    // A wet cut carries a skin on the wood above the bow wave. Sample
    // fixed material points against the actual displaced sheet. Use
    // only spare slots after publishing every airborne parcel.
    for(auto& [Owner,Film]:CutFilms) {
        auto* Beam=Owner.Get();
        const auto* Wood=Beam?S.Parts.Find(Beam):nullptr;
        if(!Wood||Wood->Finish!=TEXT("log")||Film.Interval<=0.f||Gravity<=0.f||
            V::DistSquared2D(Beam->Bounds.Origin,S.Camera)>FMath::Square(2000.)) continue;
        const FWaterHull Hull(Beam);
        if(Hull.Cap<=1.||!Hull.Ends) continue;
        const FQuat Frame=Beam->GetComponentQuat();
        const V Axis=Frame.GetAxisZ();
        const double Radius=Hull.Cap/Axis.Size2D(),HalfLength=Hull.Arm.Size()*(Hull.Ends+.5);
        const V Linear=Beam->GetPhysicsLinearVelocityAtPoint(Hull.Centre);
        const V Spin=Beam->GetPhysicsAngularVelocityInRadians();
        const V Previous=Hull.Centre-Linear*Film.Interval;
        if(V::DistSquared(Previous,Film.Centre)>Radius*Radius) FMemory::Memzero(Film.DrainUntil);
        const double Lifetime=FMath::Sqrt(2.*Radius/Gravity);
        // One diameter of fall on a stationary cut. Use this clock to
        // recover the interval since immersion, including a moving cut.
        const double DiskTime=FMath::Sqrt(4.*Radius/Gravity);
        // Diameter at Bond number one, in cm (water at 0.072 N/m).
        const double CapillaryDepth=200.*FMath::Sqrt(.072/(1000.*.01*Gravity));
        constexpr int Count=FCutFilm::Sectors;
        const double Core=DropDiameter(FMath::Min(2.4,.15*FMath::Sqrt(4.*Radius*HalfLength/Count)));
        for(int j=0;j<Count;++j) {
            const double Phase=j*(2.*UE_DOUBLE_PI/Count);
            const V Spoke=Frame.RotateVector(V(FMath::Cos(Phase),FMath::Sin(Phase),0.));
            for(int Band=-2;Band<=2;++Band) {
                const bool Cap=FMath::Abs(Band)==2;
                // Distribute the samples by disk area and stagger the
                // longitudinal stations so the tracks follow the roll.
                const double U=(((7*j)%Count)+.5)/Count;
                const V Offset=Spoke*(Cap?Radius*FMath::Sqrt(U):Radius);
                const double Station=HalfLength*(Cap?Band*.5:(Band+U-.5)*(2./3.));
                const V Site=Hull.Centre+Axis*Station+Offset;
                float& End=Film.DrainUntil[Band+2][j];
                const int Cell=CellAt(Site);
                if(Cell<0||H[Cell]<=.7f||Bed[Cell]>=1499.f||Site.Z<Bed[Cell]-.5||
                    (!Aperture.IsEmpty()&&Aperture[Cell]<=0.f)) {End=0.f;continue;}
                const double Clear=Site.Z-SurfaceZ(Site-Origin,Cell);
                const double Limit=Cap?DiskTime:Lifetime;
                const double Lift=Linear.Z+(Spin^(Site-Hull.Centre)).Z;
                if(Clear<=0.) {
                    End=float(Seconds+Limit);
                    Film.WetLift[Band+2][j]=float(Lift);
                    continue;
                }
                if(End<=0.f||(!Cap&&End<=Seconds)||Instances.Num()>=ImpactSprayLimit) continue;
                const double Age=FMath::Max(0.,Limit-(End-Seconds));
                // The cut can fall with its water. Retire the trailing
                // parcel by the same relative travel that positions it.
                // Free fall alone cannot start a trail on dry grain.
                const double Delta=Lift-Film.WetLift[Band+2][j];
                const double Travel=.5*Gravity*Age*Age+.5*Age*Delta;
                if(Travel>=(Cap?2.:1.)*Radius) {End=0.f;continue;}
                if(Travel<=0.) {if(End<=Seconds) End=0.f;continue;}
                V Normal=Cap?Axis*(Band*.5):Spoke;
                V Down=V::VectorPlaneProject(-Up,Normal);
                const double Fall=Down.Size();
                if(!Down.Normalize()) continue;
                // The growing trail fills from the coating. Its volume
                // scales with x*(1-x)^2 for x=Travel/Radius, peaking at
                // x=1/3. Beyond that point stretch the same parcel until
                // it meets the pool or the rim. Length below clips the
                // submerged part without compressing it into the air.
                // After one radius the back of the stream leaves the
                // source. Advect that same volume down the remaining
                // chord until the last water leaves the wood.
                const double WidthCm=Cap&&Travel>Radius/3.?
                    Core*FMath::Sqrt(4.*Radius/(27.*FMath::Min(Travel,Radius))):Core*(1.-Travel/Radius);
                // Stop at the disk boundary or the end of the barrel.
                // Limit the straight highlight by cylinder curvature so
                // neither end clears the wood by more than its radius.
                const double Along=Down|Axis,Radial=Down|Offset;
                const double Room=Cap?FMath::Sqrt(FMath::Max(0.,Radius*Radius-Offset.SizeSquared()+Radial*Radial))-Radial:
                    FMath::Min(2.*FMath::Sqrt(Radius*WidthCm),(HalfLength-FMath::Sign(Along)*Station)/FMath::Max(.0001,FMath::Abs(Along)));
                const double FrontCm=FMath::Min3(Room,Clear,Travel*Fall);
                const double BackCm=Cap?FMath::Max(0.,Travel-Radius)*Fall:0.;
                const double Length=FrontCm-BackCm;
                if(Length<=WidthCm) {
                    if(Cap&&(Length<=0.||End<=Seconds)) End=0.f;
                    continue;
                }
                V Centre=Site+Down*(BackCm+.5*Length);
                if(!Cap) {
                    Normal=V::VectorPlaneProject(Centre-Hull.Centre,Axis).GetSafeNormal();
                    Centre=Hull.Centre+Axis*((Centre-Hull.Centre)|Axis)+Normal*Radius;
                    Down=V::VectorPlaneProject(Down,Normal).GetSafeNormal();
                }
                if(Cap) {
                    // A broad stream wets the flat cut. Spread the excess
                    // across the face while keeping its section and length.
                    // Both ends must have room for the wider chord.
                    const V CrossCut=Normal^Down;
                    const double SideCm=Offset|CrossCut;
                    const double Furthest=FMath::Max(FMath::Abs(Radial+BackCm),FMath::Abs(Radial+FrontCm));
                    const double HalfChord=FMath::Sqrt(FMath::Max(0.,Radius*Radius-Furthest*Furthest));
                    const double Available=2.*(HalfChord-FMath::Abs(SideCm));
                    const double Section=WidthCm*WidthCm;
                    const double Across=FMath::Max(WidthCm,FMath::Min3(Length,Available,Section/CapillaryDepth));
                    // An oblique stream at the rim still has a finite
                    // width. Seat its enclosing capsule on the disk by
                    // keeping both cap centres one cap radius inside.
                    if(Across>Available) {
                        const double HalfStream=.5*Across;
                        const double SeatBound=FMath::Sqrt(FMath::Max(0.,FMath::Square(Radius-HalfStream)-FMath::Square(Furthest-HalfStream)));
                        Centre+=CrossCut*(FMath::Clamp(SideCm,-SeatBound,SeatBound)-SideCm);
                    }
                    // The cut supports the back of the parcel. Centring
                    // the stream on the cut buries half of it in the wood.
                    const double FilmDepth=Section/Across;
                    Centre+=Normal*(.5*FilmDepth);
                    Instances.Emplace(FRotationMatrix::MakeFromZX(Down,Normal).ToQuat(),Centre,V(FilmDepth,Across,Length)*.01);
                } else {
                    Instances.Emplace(FRotationMatrix::MakeFromZ(Down).ToQuat(),Centre,V(WidthCm,WidthCm,Length)*.01);
                }
                if(Cap&&FrontCm==Room&&Age>0.) {
                    // The ellipsoid just reached the lower rim. Its three
                    // diameters give the volume of the rounded parcel.
                    const double D=FMath::Pow(WidthCm*WidthCm*Length,1./3.);
                    const V Out=(Offset+Down*Room)/Radius;
                    if(-Out.Z*1000.*(.01*Gravity)*FMath::Square(.01*D)<=6.*.072) continue;
                    const V Lip=Site+Down*Room;
                    const V Tip=Lip+Out*(.5*D);
                    const int Face=CellAt(Tip);
                    if(Face<0||H[Face]<=.7f||Bed[Face]>=1499.f||(!Aperture.IsEmpty()&&Aperture[Face]<=0.f)||
                        Tip.Z-.5*D<=SurfaceZ(Tip-Origin,Face)) continue;
                    // The stream falls only through the available run,
                    // retaining both the translation and roll of the lip.
                    const double AlongCut=2.*FMath::Sqrt(Travel*Fall*Room)/Age;
                    const V Speed=Linear+(Spin^(Lip-Hull.Centre))+Down*AlongCut;
                    Film.AtLip.Add({Tip,Speed,.57f,float((D-.43)/.483),false,true});
                    End=0.f;
                }
            }
        }
    }
    // A single instanced pool grows to the largest wave and then sleeps.
    const int Existing=Mist->GetInstanceCount();
    if(Instances.Num()>Existing) {
        TArray<FTransform> Extra;
        Extra.Append(Instances.GetData()+Existing,Instances.Num()-Existing);
        Mist->AddInstances(Extra,false,true,false);
    }
    Mist->SetVisibility(!Instances.IsEmpty());
    if(!Instances.IsEmpty()) {
        while(Instances.Num()<Existing) Instances.Emplace(FQuat::Identity,Origin,V::ZeroVector);
        Mist->BatchUpdateInstancesTransforms(0,Instances,true,true,true);
    }
}

void FFlood::SprayCloud(FStreet& S) const
{
    // Bin the live spray by height and radial direction. The mist drifts
    // with the drops and disappears when the last ones reach the ground.
    struct FParcel { V Sum=V::ZeroVector,Fall=V::ZeroVector; double Area=0.; int Count=0; };
    FParcel MistCells[12];
    // Integrate the faster airborne parcels around the player in
    // world-aligned bins. Keep the pressure jet on its finer radial grid.
    FParcel Plumes[25];
    constexpr double Pitch=222.;
    const V Here=S.Player.Pos();
    const int X0=FMath::RoundToInt(Here.X/Pitch)-2;
    const int Y0=FMath::RoundToInt(Here.Y/Pitch)-2;
    for(const auto& Drop:Sprays) {
        if(!Drop.Nozzle) {
            if(Drop.Speed.SizeSquared()<195.*195.) continue;
            const int X=FMath::RoundToInt(Drop.Point.X/Pitch)-X0;
            const int Y=FMath::RoundToInt(Drop.Point.Y/Pitch)-Y0;
            if(X<0||Y<0||X>=5||Y>=5) continue;
            auto& Cloud=Plumes[Y*5+X];
            Cloud.Sum+=Drop.Point;
            Cloud.Fall+=Drop.Speed;
            Cloud.Area+=FMath::Square(DropDiameter(Drop.Size));
            ++Cloud.Count;
            continue;
        }
        const V R=Drop.Point-Origin;
        const int i=4*FMath::Clamp(int(R.Z/97.),0,2)+(R.X>0?1:0)+(R.Y>0?2:0);
        auto& Bin=MistCells[i];
        Bin.Sum+=Drop.Point;
        Bin.Fall+=Drop.Speed;
        Bin.Area+=Drop.Size*Drop.Size;
        ++Bin.Count;
    }
    for(int i=0;i<25;i++) {
        const auto& Cloud=Plumes[i];
        if(Cloud.Count<5) continue;
        const V Speed=Cloud.Fall/Cloud.Count;
        const double Radius=FMath::Min(127.,68.+Cloud.Count*2.);
        const double Density=FMath::Min(.135,Cloud.Area*2.7/(Radius*Radius));
        S.DepositAir(Cloud.Sum/Cloud.Count-Speed*.056,Radius,S.Tune.MistDensity*Density,
            Seconds,(X0+i%5)*1.71f+(Y0+i/5)*.81f,.56+FMath::Min(.61,FMath::Abs(Speed.Z)*.002),
            FLinearColor(.89f,.947f,1.f));
    }
    for(int i=0;i<12;i++) {
        const auto& Cell=MistCells[i];
        if(!Cell.Count) continue;
        const V Speed=Cell.Fall/Cell.Count;
        const double Radius=53.+12.*(i/4);
        const double Height=1.17+FMath::Min(.67,FMath::Abs(Speed.Z)*.002);
        const double Coverage=Cell.Area/(Radius*Radius*Height);
        S.DepositAir(Cell.Sum/Cell.Count-Speed*.038,Radius,S.Tune.MistDensity*Coverage*.68,
            Seconds,i*1.52f,Height,FLinearColor(.91f,.957f,1.f));
    }
}

void FFlood::ScheduleSurface(float Dt,bool Moving)
{
    // At 30 Hz a game frame can overshoot the next film deadline by
    // nearly a full tick. Preserve that time without building up a
    // queue of draws during a quiet period or a long frame.
    UntilDraw-=Dt;
    // Keep a change made between upload slots until its deadline,
    // even when that change was the last falling crest.
    SurfacePending|=Moving;
    if(Sheet&&!SurfacePending) {
        UntilDraw=FMath::Max(0.f,UntilDraw);
        return;
    }
    if(!Sheet||UntilDraw<0.f) {
        UntilDraw=FMath::Max(0.f,UntilDraw+1.f/24.f);
        SurfacePending=false;
        SurfaceDirty=true;
    }
}

void FFlood::Wade(FStreet& S,FCreature& Animal,float Dt)
{
    int Contacts=0;
    const bool Resolved=WaterSections<false>(*this,S,Animal,[&](int Leg,V At,const FWaterLeg& Link,double Half,double Radius,V Shape) {
        if(Leg==4) {
            const int Before=Breakers.Num();
            WakeSection(At,Link.Velocity,Half,Radius,Dt,{},Shape);
            if(S.SurgeRun&&!S.ProfileRun&& &Animal==&S.Player) for(int j=Before;j<Breakers.Num();++j) {
                const auto& Lip=Breakers[j];
                UE_LOG(LogTemp,Display,TEXT("Shoulder roll %d offset %s stream %s rise %.2f feed %.2f"),
                    S.Frame-48,*(Lip.Foot-At).ToCompactString(),*Lip.Throw.ToCompactString(),
                    .5*Lip.Throw.Z*Lip.Throw.Z/Gravity,Lip.FeedDepth);
            }
            return;
        }
        Link.Load(*this,Animal,Leg,At,Half,Radius,Dt,S.SurgeRun&& &Animal==&S.Player&&S.Frame%6==0);
        const V Stroke=!Link.Support&&Animal.Wading>0.f&&Animal.Stun<=0.f&&!Animal.Trapped?
            Animal.Pads[Leg].WaterStroke*Link.SurfaceShare+Link.BendStroke:V::ZeroVector;
        const int PriorWave=Bows.Num();
        WakeSection(At,Link.Velocity,Half,Radius,Dt*float(ShinCoupling),{},{},Shape,Stroke);
        if(S.SurgeRun&&!S.ProfileRun&& &Animal==&S.Player&&PriorWave<Bows.Num()&&Bows.Last().Forward>0.) {
            const auto& Face=Bows.Last();
            UE_LOG(LogTemp,Display,TEXT("Driven crest %d leg %d axial %.4f pressure %.3f radius %.3f bias %.3f"),
                S.Frame-48,Leg,Face.Forward,Face.Pressure,Face.Radius,Face.Bias);
        }
        Contacts++;
    });
    if(!Resolved) Wake(Animal.Body,Dt);
    if(S.SurgeRun&& &Animal==&S.Player&&Contacts)
        UE_LOG(LogTemp,Display,TEXT("Water shins %d patches %d"),S.Frame-48,Contacts);
}

void FFlood::Update(FStreet& S,float Dt)
{
    const bool Timing=S.SurgeRun&&S.ProfileRun;
    auto Stamp=[&]() {return Timing?FPlatformTime::Seconds():0.;};
    const double Start=Stamp();
    Gravity=S.Tune.Gravity;
    // Keep an older save's exact velocity and phase until motion resumes.
    // Seed before bed, pressure or player motion can change the discharge.
    if(Dt>0.f&&SwellRun.IsEmpty()&&Seconds>0.f) AdvanceSwell(Seconds);
    const V Here=S.Player.Pos();
    RefreshBed(S);
    const bool Reflow=Runoff>0;
    Runoff=FMath::Max(0.f,Runoff-Dt);
    const int Local=CellAt(Here);
    const bool Wading=(Local>=0&&H[Local]>2.f&&Here.Z-S.Player.Radius()<Bed[Local]+H[Local])||
        PadInWater(*this,S.Player);
    // Buoyancy is a property of each wet body, even if the player
    // has left the grid. A still pool can skip the grid solve below.
    auto Occupied=[&](const FCreature& Animal) {
        return Animal.Body&&(ImmersionDepth(Animal.Pos(),Animal.Radius())>0.||PadInWater(*this,Animal));
    };
    // Test before advancing. Removing a spent wave changes the mesh too.
    const bool Falling=!Rings.IsEmpty()||!Breakers.IsEmpty()||!FallingFilm.IsEmpty()||!SurfacePrints.IsEmpty()||!Heave.IsEmpty()||!DropWaves.IsEmpty()||
        !Sprays.IsEmpty()||!Landings.IsEmpty();
    // A newly published surface can meet a still-falling tip at the
    // end of the last interval. Its return travels with this step too.
    if(Dt>0.f&&!Breakers.IsEmpty()) CatchCrests();
    const bool Receding=!Bows.IsEmpty();
    if(Receding) CarryWakes(*this,Dt);
    // Newly landed crests have already travelled for the submerged
    // fraction of this step. Advance only the older fronts above.
    FReturnAir AfterFlow;
    Curl(Dt,&AfterFlow);
    if(S.SurgeRun&&!S.ProfileRun&&Dt>0.f&&FParse::Param(FCommandLine::Get(),TEXT("WaterSight"))) {
        // Follow a struck crest in the same camera as the timber and spray.
        // Sample before issuing new strips and after resolving the old ones.
        for(const auto& Lip:Breakers) if(Lip.MetAt>0.&&Lip.Age-Lip.MetAt<Dt) {
            const V Tip=Lip.TipAt(Lip.MetAt,Gravity);
            const V Eye=S.Lens.UnrotateVector(Tip-S.Camera);
            UE_LOG(LogTemp,Display,TEXT("Water exchange %d from %s at %s eye %s before %.2f after %.2f span %.4f s"),
                S.Frame-48,*(Lip.Foot-Origin).ToCompactString(),*(Tip-Origin).ToCompactString(),*Eye.ToCompactString(),
                Lip.Throw.Z-Gravity*Lip.MetAt,Lip.Throw.Z-Gravity*Lip.MetAt+Lip.KickZ,Lip.MetFeed);
        }
    }
    const double Staged=Stamp();
    double WakeEnd=Staged,StepEnd=Staged;
    const bool Settled=Seconds>=SettleAfter&&Remaining<=0.f;
    const bool Solving=!Settled||Wading||Reflow||Occupied(S.Rival)||Occupied(S.Scout);
    if(Solving) {
        MeasureBreach(S,Dt);
        const int BeforeCrests=Breakers.Num();
        PeelCrests();
        if(S.SurgeRun&&!S.ProfileRun) for(int j=BeforeCrests;j<Breakers.Num();++j) {
            const auto& Lip=Breakers[j];
            UE_LOG(LogTemp,Display,TEXT("Deep crest %d at %s rise %.2f cm speed %.1f cm/s"),
                S.Frame-48,*(Lip.Foot-Origin).ToCompactString(),.5*Lip.Throw.Z*Lip.Throw.Z/Gravity,(Lip.Flow+Lip.Throw).Size2D());
        }
        // PeelCrests sampled the pool before Step. Advance just these
        // new lips alongside that water and their spray. Earlier releases
        // were already integrated by Curl, including any returning film.
        if(Breakers.Num()>BeforeCrests) AdvanceBreakers(Dt,BeforeCrests,&AfterFlow);
        ObstructMasts(*this,S,Dt);
        Wade(S,S.Player,Dt);Wade(S,S.Rival,Dt);Wade(S,S.Scout,Dt);
        for(auto* M:S.Vehicles) Wake(M,Dt);
        for(const auto& [M,Part]:S.Parts) if(WaterDebris(Part)&&Part.Size.GetMax()>WakeSpanCm) Wake(M,Dt);
        WakeEnd=Stamp();
        Step(Dt);
        StepEnd=Stamp();
        AdvectFoam(Dt);
        Wash(S,Dt);
        TransportDye(Dt);
    } else if(!CutFilms.IsEmpty()) CutFilms.Reset();
    // The new bubbles already travelled with the returning front.
    // Advect only the older air over the whole step.
    // Step can have filled a new receiver since Curl measured it.
    // Never reshape more than the fresh gain at publication.
    if(!AfterFlow.IsEmpty()) {
        // Several tips can share the maximum below. Apportion just that
        // new air before the current carries their marks to different cells.
        struct FShare {double Sum=0.;float Peak=0.f;TArray<FBreaker*,TInlineAllocator<2>> Tips;};
        TMap<int,FShare,TInlineSetAllocator<8>> Fresh;
        for(auto* Pool:{&FallingFilm,&SurfacePrints}) for(auto& Lip:*Pool) if(Lip.PrintAir>0.f&&Lip.Age==Lip.ReturnedAt) {
            const int Seat=CellAt(Origin+V(Lip.PrintAt.X,Lip.PrintAt.Y,0.));
            Lip.PrintAir=RunoutFraction(Seat)>0.f?FMath::Clamp(Lip.ReturnedAir(Seat)-Froth[Seat],0.f,Lip.PrintAir):0.f;
            if(AfterFlow.Num()==1||Lip.PrintAir<=0.f) continue;
            auto& Claim=Fresh.FindOrAdd(Seat);
            Claim.Sum+=Lip.PrintAir;
            Claim.Peak=FMath::Max(Claim.Peak,Lip.PrintAir);
            Claim.Tips.Add(&Lip);
        }
        for(const auto& Pair:Fresh) if(Pair.Value.Tips.Num()>1)
            for(auto* Lip:Pair.Value.Tips) Lip->PrintAir*=float(Pair.Value.Peak/Pair.Value.Sum);
    }
    for(const auto& [Cell,Fraction]:AfterFlow) if(H[Cell]>1.f&&Bed[Cell]<450.f&&
        (Aperture.IsEmpty()||Aperture[Cell]>0.f)) Froth[Cell]=FMath::Max(Fraction,Froth[Cell]);
    const double Carried=Stamp();
    // The outlet jet has no rigid contacts. Integrate it in the same
    // gravity, wind and water field as breaking-wave spray. Emit by time
    // so a slower frame cannot turn a torrent into a trickle.
    if(Remaining>0) {
        const double Head=FMath::Sqrt(HeadRatio());
        JetRemainder+=Dt*874.f*Head;
        const int Emit=FMath::FloorToInt(JetRemainder);
        JetRemainder-=Emit;
        const double Reach=FMath::Min(.415,622.*Head/double(Gravity));
        const double Now=FMath::Max(0.,double(Seconds-Dt));
        for(int i=0;i<Emit&&ReserveImpact(1);i++) {
            const V D=S.WeatherNoise.VRand();
            const double Size=S.WeatherNoise.FRand();
            // The common Whitewater step advances all the way from Now.
            // Break the film at different heights, before it necks down.
            const double T=FMath::Min(Reach,Now)*(.23+.41*(.5+.5*D.Z));
            const auto Parcel=StreamAt(i%Streams,Now,T,T/FMath::Max(.001,Reach),
                Head,Gravity,Bed[Source]-Origin.Z-2.);
            const V Out=V::VectorPlaneProject(D,Parcel.Velocity.GetSafeNormal()).GetSafeNormal();
            const V At=Origin+Parcel.Position+Out*Parcel.Radius;
            const V Jet=Parcel.Velocity+(Out*(166.-111.*Size)+D*48.)*Head;
            Sprays.Add({At,Jet,2.38f,float(1.31+5.25*Size*Size),true});
        }
    }
    if(Seconds<14.f||Wading||(Settled&&Solving)||!Sprays.IsEmpty()||!Landings.IsEmpty()) Whitewater(S,Dt);
    const double AirEnd=Stamp();
    StepRipples(Dt);
    const double RippleEnd=Stamp();
    // Seconds stops when Step rests. A later cutoff on that frozen
    // clock would keep publishing the same surface indefinitely.
    const bool Moving=Solving||Falling||Receding||BreakersActive;
    if(Local>=0||Sheet||Moving) ScheduleSurface(Dt,Moving);
    if(!Immersed&&Local>=0) {
        const double Radius=S.Player.Radius();
        const FWetSection Chest(*this,Here,Radius,Local);
        if(Chest.Wet>=.5) {
            Immersed=true;
            Passage=Here;
            const double Slip=(Chest.Flow-S.Player.Body->GetPhysicsLinearVelocity()).Size();
            const float Hit=FMath::Min(1.,Slip/FMath::Sqrt(FMath::Max(1.,Gravity*Radius)));
            if(Hit>0.f) {
                S.Shake=FMath::Max(S.Shake,.13f*Hit);
                S.Sound(TEXT("pad2"),Here,.79f*Hit);
            }
            UE_LOG(LogTemp,Display,TEXT("Water passed the player's centre at %.2f seconds, depth %.1f cm, body %.1f cm slip %.1f cm/s"),
                Seconds,H[Local],Chest.Wet*2.*Radius,Slip);
        }
    }
    if(Immersed&&Immersion<1.5) {
        Immersion+=Dt;
        if(Immersion>=1.5)
            UE_LOG(LogTemp,Display,TEXT("Current moved player %.1f cm in 1.5 s after immersion"),V::Dist2D(Here,Passage));
    }
    const bool Walking=!S.Defeat&&S.Stage<FStreet::Leaving;
    for(FCreature* Animal:{&S.Player,&S.Rival})
        Push(Animal->Body,.94f,Dt,false,Walking&&Animal->Mass>0?Animal:nullptr);
    Push(S.Scout.Body,.94f,Dt);
    for(auto* M:S.Vehicles) Push(M,.83f,Dt);
    for(auto& Hm:S.Crowd) PushBones(Hm.Bones,Dt);
    for(auto& [M,Part]:S.Parts) if(WaterDebris(Part)||Part.Kind==FPart::Meat) {
        const bool Timber=Part.Finish==TEXT("log");
        FVector2f CutDip=FVector2f::ZeroVector;
        const float Coating=Push(M,Part.SpecificGravity(),Dt,Timber,nullptr,Timber?&CutDip:nullptr);
        if(Coating>0.f) S.WetTimber(M,Coating,CutDip,CutFilms.Find(M));
        if(Seconds>=3.f&&Seconds-Dt<3.f&&Part.Finish==TEXT("log")&&V::Dist2D(Part.Center,Origin)<3400) {
            double Drift=V::Distance(M->GetComponentLocation(),Part.Center);
            UE_LOG(LogTemp,Display,TEXT("Timber displacement %.0f cm after 3s at depth %.1f"),Drift,Depth(M->GetComponentLocation()));
        }
    }
    if(Timing) UE_LOG(LogTemp,Display,
        TEXT("Water work %d setup %.4f wakes %.4f solve %.4f carry %.4f spray %.4f ripple %.4f bodies %.4f"),
        S.Frame-48,(Staged-Start)*1000.,(WakeEnd-Staged)*1000.,(StepEnd-WakeEnd)*1000.,(Carried-StepEnd)*1000.,
        (AirEnd-Carried)*1000.,(RippleEnd-AirEnd)*1000.,(Stamp()-RippleEnd)*1000.);
}
