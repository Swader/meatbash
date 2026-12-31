#pragma once
#include "CoreMinimal.h"

class UProceduralMeshComponent;
class UPrimitiveComponent;
class UInstancedStaticMeshComponent;
struct FStreet;
struct FCreature;

// Centimetres. Each interior edge has one signed flux shared by two cells.
struct FFlood
{
    static constexpr int N=97,Cells=N*N,Source=Cells/2;
    static constexpr float Width=91.f;
    static constexpr double CourseLimit=620.;
    FVector Origin=FVector::ZeroVector;
    float Remaining=0,Seconds=0,UntilDraw=0;
    float Gravity=980.f;
    bool Immersed=false;
    TArray<float> H,Qx,Qy,Bed,Transfer,Dx,Dy;
    UProceduralMeshComponent* Sheet=nullptr;
    FIntRect MeshBounds=FIntRect(0,0,0,0);
    // Keep the nozzle samples fixed. Spend the remaining fine
    // intervals where the player is moving through the water.
    struct FMeshAxis {
        struct FPoint {int Cell;float Fraction,Position;};
        TArray<FPoint> Detail;
        int Sample[N]={};
        int Focus=MIN_int32;
        bool Refined=false,PressureFit=false;
        // A supplied tank exposes its plate by default. A street
        // flood can carry pressure waves without that gate.
        void Resolve(float Position,const FFlood* Pool,int AxisStride,bool MeasureGate=true);
    } MeshX,MeshY;
    TArray<FVector> P,Normals;
    TArray<FVector2D> UV,Pigment,FoamTravel;
    TArray<FColor> Colors;
    void Open(FStreet& S,FVector Point,float Reservoir);
    void Spill(FVector Puddle,FVector Speed,double Water);
    void Step(float Dt);
    void Extend(FStreet& S);
    void SampleBed(FStreet& S,int Pad);
    TSet<int32> ChangedBed;
    TOptional<uint64> JetScreen; // fixed obstructions between the riser and its 7 by 7 landing cells
    float Runoff=0;
    float Ground(FStreet& S,int i) const;
    void Invalidate(const FBox& Bounds);
    void RefreshBed(FStreet& S);
    void VesselWall(const FStreet& S);
    void MeasureBreach(const FStreet& S,float Dt=0.f);
    TArray<float> Aperture;
    struct FDroplet {FVector Point,Speed; float Life,Size; bool Nozzle=false,PendingFilm=false;};
    // Depth follows each material point for one completed water step.
    struct FCutFilm {
        static constexpr int Sectors=16;
        FVector Centre=FVector::ZeroVector;
        FQuat Rotation=FQuat::Identity;
        float Depth[2*Sectors]{},Interval=0.f;
        TOptional<double> FaceGap[2]; // signed separation at each non-spinning disk centre
        uint16 WetSide=0,WetBark=0;
        // Last immersion follows the grain around three barrel rings
        // and across both disks. Only the renderer drains this coating.
        float DrainUntil[5][Sectors]{};
        float WetLift[5][Sectors]{}; // vertical speed at last wet sample, cm/s
        // A stream still touches the cut in this pose. Transfer it
        // once to the free pool before the next flight step.
        TArray<FDroplet> AtLip;
    };
    TMap<TWeakObjectPtr<UPrimitiveComponent>,FCutFilm> CutFilms;
    void Wake(UPrimitiveComponent* Body,float Dt);
    void Wade(FStreet& S,FCreature& Animal,float Dt);
    struct FBarrelSweep {
        double TotalVolume,SideVolume;
        FVector TowardEnd;
        int Stern=INDEX_NONE;
        double Paired=0.,LeeHead=0.;
    };
    void WakeSection(FVector At,FVector Velocity,double Half,double Radius,float Dt,
        TOptional<FBarrelSweep> Displacement={},TOptional<FVector> Chest={},TOptional<FVector> Shin={},
        FVector Stroke=FVector::ZeroVector);
    // At age zero the section bears against a hull. The released
    // pressure travels with the water and spreads away from the track.
    struct FBow {
        FVector Point,Axis;
        double Radius,Pressure;
        double Age=0.,Bias=0.,Forward=0.;
        // Crest advance relative to this packet, integrated through changes in depth.
        double Phase=0.;
        // The leg advances with the wave crest in the normal
        // direction. The current transports the released pair.
        FVector Travel(double Side) const {
            const FVector Across(-Axis.Y,Axis.X,0.);
            return Axis*Forward+Across*(Side*FMath::Sqrt(FMath::Max(0.,1.-Forward*Forward)));
        }
        // The two flanks divide wave energy, proportional to height
        // squared. A released wake already carries its own share.
        double Head(double Side) const {
            return Bias==0.?Pressure:Pressure*FMath::Sqrt(1.+Bias*FMath::Clamp(Side,-1.,1.));
        }
    };
    TArray<FBow> Bows;
    void Footprint(FVector At,FVector Speed,float Radius);
    struct FRing {
        FVector Point,Drift;
        float Age,Radius,Amplitude,Speed;
        float Ejection=0.f;
        // A stopped stroke curls against the stream that carries it.
        FVector Upstream=FVector::ZeroVector;
        FVector LaunchSlip=FVector::ZeroVector;
        // The spray pass samples every second spoke. Only an emitted
        // drop takes the extra tip velocity out of the attached film.
        static constexpr int TipCount=40;
        static constexpr double JetRise=.28;
        uint64 ReleasedTips=0;
        // A falling strip is wider across the current. Radius still
        // measures the equal-area disk used for its impulse and energy.
        double BeamAspect=1.;
        // A drop has a free rim even at zero slip. Retain its
        // incident shape as the carrying water changes direction.
        TOptional<FVector> JetSlip{};
        double OuterSeat() const { return Radius*FMath::Sqrt(BeamAspect); }
        double SupportSeat(FVector Gap) const {
            if(BeamAspect==1.) return Radius;
            const double Along2=FMath::Square(Upstream|Gap)/FMath::Max(1.e-12,Gap.SizeSquared2D());
            return Radius*FMath::Sqrt(FMath::Lerp(BeamAspect,1./BeamAspect,FMath::Min(1.,Along2)));
        }
        double PinchTime(double G) const { return .42*Ejection/G; }
        // The airborne strip and the receiving film sample the same
        // released spokes. Interpolate through the angular seam.
        double TipShare(double Spoke) const {
            if(Spoke<0.) Spoke+=TipCount;
            const int Sample=FMath::FloorToInt(Spoke);
            const int A=Sample%TipCount,B=(A+1)%TipCount;
            return FMath::Lerp(double((ReleasedTips>>A)&1),double((ReleasedTips>>B)&1),Spoke-Sample);
        }
        // A grazing impact opens a fan downstream. The thin upstream
        // film returns before the tips, and carries no free spray.
        struct FLip {
            FVector Out;
            double Ridge,Jet,Height,Spread,Seat;
            // Span of the sheet from the root (0) to the free edge (1).
            double Slant() const { return .046+.14*Jet; }
            double Footprint(double U=1.) const { return Spread*(.82+.13*U+Slant()*U*U); }
        };
        // Point follows a free parcel. The immersed base and the wet
        // fingers sweep up progressively more water than that parcel.
        struct FLoadedLip {
            FVector Lag=FVector::ZeroVector,Shear=FVector::ZeroVector;
            double BaseRate=1.,TipRate=1.,Reach=0.;
            double Stretch(const FLip& L) const {
                return FMath::Max(0.,Shear|L.Out)*FMath::Min(1.,L.Jet);
            }
            FVector ShedCorrection(const FLip& L,FVector Relative) const {
                const double Push=FMath::Max(0.,Relative|L.Out)*FMath::Min(1.,L.Jet);
                return Relative*(BaseRate-1.)+L.Out*(Push*(TipRate-BaseRate));
            }
        };
        FLoadedLip Entrain(double Time,double G) const;
        FVector FallingSlip(const FFlood& Flood,double Dt,double Fall) const;
        FLip Lip(double Phi) const {
            const FVector Out(FMath::Cos(Phi),FMath::Sin(Phi),0.);
            const double Phase=Radius*3.71;
            const FVector& Relative=JetSlip.Get(Drift);
            const double Along=Upstream.IsZero()?FMath::Clamp((Relative|Out)/23.,-1.,1.):(Upstream|Out);
            const double Skew=Upstream.IsZero()?FMath::Min(1.,Relative.Size()/26.):1.;
            const double Rim=Phi+.113*FMath::Sin(3.*Phi+Phase)+.078*FMath::Cos(4.*Phi-Phase);
            const double Ridge=FMath::Sin(9.*Rim+Phase)+.67*FMath::Cos(6.*Phi-Phase*.7)
                +.41*FMath::Sin(17.*Phi+Phase*3.);
            const double Lobe=FMath::Sin(2.*Phi+Phase*.72)*.11+.13*FMath::Sin(3.*Phi-Phase);
            const double Drive=FMath::Clamp(.91+Lobe+.54*Along-.29*Skew,.08,1.08);
            const double Jet=FMath::SmoothStep(.18,1.52,Ridge)*Drive;
            const double Seat=BeamAspect==1.?Radius:
                Radius/FMath::Sqrt(1./BeamAspect+(BeamAspect-1./BeamAspect)*Along*Along);
            return {Out,Ridge,Jet,(.74+.057*Ridge)*Drive+JetRise*Jet,
                FMath::Clamp(.84+.27*Along+.16*Lobe+.08*Ridge,.49,1.12),Seat};
        }
    };
    TArray<FRing> Rings,Landings;
    // The short waves returning from spray do not consume crown slots.
    TArray<FRing> DropWaves;
    void RimEntry(FVector At,FVector Velocity,FVector Outlet,double Radius,double Dt);
    void ShedFilm(FVector From,FVector To,double Radius,double Dt,FVector CutNormal=FVector::ZeroVector,
        TOptional<double> PriorDepth={});
    void ShinStroke(FVector At,FVector Motion,FVector Change,double Radius,FVector Covariance);
    // Last measured hock on each animal. Transient like the wavelets.
    struct FHockTrace {
        TWeakObjectPtr<UPrimitiveComponent> Body;
        int Step=INDEX_NONE;
        struct FCut {
            FVector Centre=FVector::ZeroVector;
            double Clearance=0.,Top=-DBL_MAX;
            FVector Bend=FVector::ZeroVector,BendRate=FVector::ZeroVector;
            TWeakObjectPtr<UPrimitiveComponent> Seat;
            int32 Tile=INDEX_NONE;
        } Cut[4];
    } Hocks[3];
    void WadingStep(FStreet& S,const FCreature& Animal,uint16 Changed,TConstArrayView<FVector> Previous,float Dt);
    TArray<float> Heave,HeaveRate;
    float RippleLife=0.f;
    void Reentry(FVector Point,float Crest);
    void StepRipples(float Dt);
    float RippleAt(FVector Point) const;
    void ReturnDrop(FVector Point,float Crest,float Age,FVector Focus);
    double DropHeight(FVector Point,uint32 Returns=MAX_uint32) const;
    TArray<float> Froth,NextFroth,Dye,NextDye;
    TArray<float> Filaments,NextFilaments;
    void DepositDye(FVector Point,FVector Size,double Mass);
    void TransportDye(double Dt);
    double ResolvedPigment() const;
    void Wash(FStreet& S,float Dt);
    void SprayCloud(FStreet& S) const;
    double HeadRatio() const { return FMath::Clamp(Remaining/980.,0.,1.); }
    // Time integral of the local current (cm), for the Doppler phase
    // of a free gravity wave. The water and bubble fields remain separate.
    TArray<FVector2f> SwellRun;
    void AdvanceSwell(float Dt);
    void AdvectFoam(float Dt);
    float Immersion=0;
    FVector Passage=FVector::ZeroVector;
    void Jet();
    struct FBreaker {
        FVector Foot,Flow,Throw;
        float HalfWidth,Age,Life,Phase;
        // A pressurised release spans the height of a vertical slit.
        float HalfHeight=0.f,FeedTime=0.f;
        // Incoming depth of a deep crest before spreading, in cm.
        float FeedDepth=0.f;
        // The two edges detach at the local waterline. Keep those
        // samples with the airborne parcel as the current moves on.
        struct FEdge {float Drop=0.f,Head=1.f;};
        FEdge Inlet[2]{};
        // Difference in forward current across a separating crest,
        // in units of its launch speed. Stays with the parcel in flight.
        float BankShear=0.f;
        // Fraction of launch head both shoulders can carry after spreading.
        float SharedHead=0.f;
        // Last descending endpoint before its foam cap is added (cm).
        // Zero stays clear. A new endpoint has no sample yet.
        float PendingDepth=-1.f;
        // Pressure can change between the leading and trailing parcels.
        // A closed height stops feeding this pulse even if it reopens.
        static constexpr int Bands=13;
        void EntryRim(double At,FVector2D (&Rim)[Bands]) const;
        struct FSupply {float Age,LostHead; uint16 Open;};
        TArray<FSupply> Changes{};
        // A rolling face can have younger water aloft after its tip lands.
        float ReturnedAt=0.f;
        // Last descending interval, before the next surface publication.
        float FallDt=0.f;
        double StartGap=-1.;
        // Subcell location and credit of the first surface return.
        // This is a marker in Froth, never a second source of air.
        FVector2f PrintAt=FVector2f::ZeroVector;
        float PrintAir=0.f,FirstWet=0.f;
        // Initial downward speed of the loaded water and sheet, cm/s.
        float PrintSpeed=0.f;
        // Splitting at a cell face reduces the covered area. Drainage
        // also reduces the density within that area.
        float PrintSurvival=1.f;
        float PrintShare() const {
            if(PrintAir<=0.f) return 0.f;
            const double Feed=Pulse(Throw.Size());
            return Feed>0.?float(FMath::SmoothStep(.14,.55,1.-(Age-ReturnedAt)/Feed)):0.f;
        }
        float ReturnedAir(int Cell) const {
            // Centre spacing averages two widths at the edge of town.
            return float(.87*FMath::Min(1.,PI*HalfWidth*HalfWidth/FFlood::WaterCellArea(Cell)));
        }
        double Pulse(double Speed) const {
            return FMath::Min(double(Age),HalfHeight>0.f?FeedTime:2.*HalfWidth/Speed);
        }
        // Only a separating wave has a moving supply surface. Zero is
        // the first parcel. Each successive station leaves one row later.
        static constexpr int Rows=9;
        struct FSupplyLine {
            float Height[Rows]{},Sampled=0.f;
            float Braking[Bands]{}; // signed velocity change at each flank, cm/s
            // Only the published tail uses these bits. No second
            // exposure of a strand that entered a higher cell.
            uint16 Entered[Rows]{};
        };
        TOptional<FSupplyLine> SupplyLine{};
        // One inelastic encounter of airborne liquid. Taper along
        // material already released. A later parcel keeps its launch.
        double MetAt=0.,MetFeed=0.,KickZ=0.,MeanKickZ=0.;
        double MeetRise(double At,double Shed=0.,int Lane=Bands/2) const {
            if(Shed>=MetFeed||At<=MetAt) return 0.;
            const double Change=Lane==Bands/2?KickZ:SupplyLine->Braking[Lane];
            return Change*(At-MetAt)*(1.-Shed/MetFeed);
        }
        FVector TipAt(double At,double G) const {
            return Foot+(Flow+Throw-FVector::UpVector*(.5*G*At))*At+FVector::UpVector*MeetRise(At);
        }
        double Column() const { return FeedDepth*(.5+.25*(Inlet[0].Head+Inlet[1].Head)); }
        double SourceLift(double Shed,double Speed) const {
            if(!SupplyLine||Shed<=0.) return 0.;
            const double Row=FMath::Min(double(Rows-1),Shed*Speed*(Rows-1)/(2.*HalfWidth));
            const int a=FMath::Min(Rows-2,int(Row));
            return FMath::Lerp(double(SupplyLine->Height[a]),double(SupplyLine->Height[a+1]),Row-a);
        }
    };
    void ReadFeed(FBreaker& Lip) const;
    static constexpr int BreakerLimit=112;
    TArray<FBreaker> Breakers;
    // Once the leading edge lands the remaining water can only fall.
    // It no longer blocks a launch or delivers momentum to the pool.
    TArray<FBreaker> FallingFilm;
    // The pool can overtake a strip before its paid air mixes away.
    // These carry only the surface footprint, never a falling mesh.
    TArray<FBreaker> SurfacePrints;
    void KeepPrint(FBreaker& A);
    void BreakSurface(FVector Foot,FVector Flow,FVector Launch,float Radius,float HalfHeight=0.f);
    double PeelRise(FVector Top,double DepthCm) const;
    void PeelCrests();
    using FReturnAir=TArray<TPair<int,float>,TInlineAllocator<8>>;
    int CrestWash(FBreaker& Lip,FVector Tip,int Cell,float Dt);
    void Curl(float Dt,FReturnAir* AfterFlow=nullptr);
    void AdvanceBreakers(float Dt,int First,FReturnAir* AfterFlow);
    int CoveredTip(FBreaker& Lip,FVector& Tip) const;
    void CatchCrests();
    void PrintCrests(bool Breached);
    void EndBreaker(int k,FVector Tip,int i,bool Landing,float Dt,FReturnAir* AfterFlow);
    void DrawBreakers(const FVector& Eye=FVector::ZeroVector);
    void DrawContacts(FStreet& S);
    double SurfaceZ(FVector LocalPoint,int Cell) const;
    void DrawCrowns();
    void DrawFront(FStreet& S);
    bool FrontActive=false;
    int MaxFront=0;
    bool JetActive=false,BreakersActive=false,SurfaceDirty=false,SurfacePending=false;
    bool ReserveImpact(int Count);
    TArray<FDroplet> Sprays;
    float JetRemainder=0;
    UInstancedStaticMeshComponent* Mist=nullptr;
    void Whitewater(FStreet& S,float Dt);
    void DrawSpray(FStreet& S);
    void ScheduleSurface(float Dt,bool Moving);
    void Draw(FStreet& S);
    FVector RoadOffset(FVector Body,double Radius) const;
    // Returns the submerged fraction sampled for the timber coating.
    float Push(UPrimitiveComponent* C,float Density,float Dt,bool Timber=false,FCreature* Swimmer=nullptr,
               FVector2f* CutDip=nullptr);
    void Update(FStreet& S,float Dt);
    void PushBones(TConstArrayView<UPrimitiveComponent*> Bones,float Dt) {
        for(auto* Bone:Bones) Push(Bone,.97f,Dt);
    }
    double ImmersionDepth(FVector At,double Radius,FVector* Current=nullptr) const;
    void Paddle(FCreature& Animal,double Radius,FVector Command,FVector Drive,float Dt);
    float Depth(FVector At) const;
    int CellAt(FVector At) const;
    // Test the physical column at the load or leak. Water above a solid
    // deck, or behind a blocked cell, cannot touch that particular seat.
    int ContactCell(FVector Site) const
    {
        const int i=CellAt(Site);
        if(i<0||H[i]<=1.f||Bed[i]>=1499.f||Site.Z<Bed[i]||
            Site.Z>=Bed[i]+H[i]||(!Aperture.IsEmpty()&&Aperture[i]<=0.f)) return INDEX_NONE;
        return i;
    }
    FVector AtCell(int I) const;
    float RunoutFraction(int Cell) const;
    static double WaterCellArea(int Cell);
    double Volume() const;
    inline static constexpr FGuid SwellLayout{0x9B32A689,0x5634443F,0xA9913024,0x866F6C31};
    static void ReadPools(FArchive& Ar,uint32 Version,TArray<FFlood>& Pools) {
        Ar.SetCustomVersion(SwellLayout,Version<0x4D420032?0:1,TEXT("SwellLayout"));
        Ar<<Pools;
    }
    friend FArchive& operator<<(FArchive& Ar,FFlood& F) {
        Ar<<F.Origin<<F.Remaining<<F.Seconds<<F.H<<F.Qx<<F.Qy<<F.Bed;
        if(Ar.IsLoading()) {
            F.SwellRun.Reset();
            F.JetScreen.Reset();
            if(Ar.CustomVer(SwellLayout)==0) return Ar;
        }
        int32 Runs=F.SwellRun.Num();
        Ar<<Runs;
        if(Ar.IsError()||(Runs!=0&&Runs!=Cells)) {Ar.SetError();return Ar;}
        if(Ar.IsLoading()) F.SwellRun.SetNumZeroed(Runs);
        for(auto& Run:F.SwellRun) {
            Ar<<Run;
            if(Ar.IsError()||!FMath::IsFinite(Run.X)||!FMath::IsFinite(Run.Y)) {Ar.SetError();break;}
        }
        return Ar;
    }
};
