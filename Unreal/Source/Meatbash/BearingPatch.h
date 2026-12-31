#pragma once
#include "CoreMinimal.h"
#include "Chaos/ImplicitObject.h"

// A rod separates all the fibres of one limb along a common tangent.
// Use distance across the rod for the falloff. Distance through the
// metal would let the far side of the same fold escape the constraint.
// Coordinates and lengths must all be in the same frame.
struct FSteelContact {
    FVector A,B,Wall,Normal;
    double Gap,Margin,Shoulder;

    // A hook can graze an edge or end just above a face without its
    // axis ever crossing the skin. Test the finite shaft as a capsule.
    // The closest pair then lies at a tip, on an edge, or at a crossing.
    template<class Test>
    static bool Witness(FVector From,FVector To,FVector P,FVector Q,FVector R,FVector& Tissue,Test Inside) {
        FVector Axis;
        if(FMath::SegmentTriangleIntersection(From,To,P,Q,R,Tissue,Axis)) return true;
        if(((Q-P)^(R-P)).SizeSquared()>1.e-20) {
            for(const auto& End:{From,To}) {
                Tissue=FMath::ClosestPointOnTriangleToPoint(End,P,Q,R);
                if(Inside(FVector::DistSquared(Tissue,End))) return true;
            }
        }
        FVector Previous=R;
        for(const auto& Corner:{P,Q,R}) {
            FMath::SegmentDistToSegmentSafe(From,To,Previous,Corner,Axis,Tissue);
            if(Inside(FVector::DistSquared(Tissue,Axis))) return true;
            Previous=Corner;
        }
        return false;
    }

    static bool Touches(FVector From,FVector To,double Radius,
                        FVector P,FVector Q,FVector R,FVector& Tissue) {
        const double Limit=Radius*Radius;
        return Witness(From,To,P,Q,R,Tissue,[Limit](double D2){return D2<Limit;});
    }

    static void SeatFace(FVector From,FVector To,FVector Backing,FVector Point,
                         FVector P,FVector Q,FVector R,double Width,FVector& Seat,FVector& Out) {
        Seat=FMath::ClosestPointOnSegment(Backing,From,To);
        Out=(Backing-Seat).GetSafeNormal(1.e-9,(Backing-Point).GetSafeNormal());

        // A glancing bar can lift a whole face without shearing its
        // edges. Keep the backing on the original side and let the
        // farther support of the two ends carry the full round gauge.
        FVector Axis=(Q-P)^(R-P);
        if(!Axis.Normalize(1.e-20)) return;
        if((Axis|Out)<0.) Axis=-Axis;
        const FVector Tip=((To-From)|Axis)>0.?To:From;
        if(((Backing-Tip)|Axis)<Width) return;
        const double Lift=Width-((P-Tip)|Axis);
        auto Work=[&](FVector At){return FMath::Square(FMath::Max(.0,Width-((At-Seat)|Out)));};
        if(Lift>0.&&3.*Lift*Lift<Work(P)+Work(Q)+Work(R)) {
            Seat=Tip;
            Out=Axis;
        }
    }

    static double Press(double Depth,double Lip) {
        return Depth<=-Lip?0.:Depth+Lip*Lip/(Depth+2.*Lip);
    }

    // Test both radii at each feature. A tip inside the swept envelope
    // must not steal the impulse from a later edge on the actual cable.
    // Only the terminal interval accepts the first envelope witness.
    enum class ESpan : uint8 { Clear, Divide, Contact };
    static ESpan Station(FVector From,FVector To,double Radius,double Reach,
                         FVector P,FVector Q,FVector R,FVector& Tissue) {
        const double Outer=FMath::Square(Radius+Reach);
        const double Limit=Reach<=.01*Radius?Outer:Radius*Radius;
        bool Possible=false;
        const bool Contact=Witness(From,To,P,Q,R,Tissue,[&](double D2) {
            Possible|=D2<Outer;
            return D2<Limit;
        });
        return Contact?ESpan::Contact:(Possible?ESpan::Divide:ESpan::Clear);
    }

    // Two corners can travel together along a rigid shaft. Limiting
    // the third to its individual draw can cut the face through the
    // shaft and stretch both of its edges. Keep the tangent component
    // of release. Restore the normal only if the real solid is cut
    // and the sum of the two squared edge lengths falls.
    static FVector SeatRelease(const Chaos::FImplicitObject& Hull,const FBox& Bounds,FVector Trial,
                               FVector P,FVector Q,FVector Out,double Height) {
        const double Push=Height-(Trial|Out);
        if(Push<=0.||((P-Trial+Q-Trial)|Out)<=Push) return Trial;
        const FVector Mid=Bounds.GetCenter(),Half=Bounds.GetExtent();
        const FVector Along(0.,0.,Half.Z);
        FVector Witness;
        Chaos::FVec3 Axis;
        if(!Touches(Mid-Along,Mid+Along,FMath::Max(Half.X,Half.Y),Trial,P,Q,Witness)||
           Hull.PhiWithNormal(Witness,Axis)>=0.) return Trial;
        return Trial+Out*Push;
    }

    FVector Fit(FVector P,double Blend=1.) const {
        const double Depth=Gap-((P-Wall)|Normal);
        if(Depth<=-Margin) return P;
        const FVector Near=FMath::ClosestPointOnSegment(P,A,B);
        const double Side=FVector::VectorPlaneProject(P-Near,Normal).Size();
        const double Limit=Gap+Shoulder;
        const double Influence=1.-FMath::SmoothStep(Limit,Limit+Shoulder*1.72,Side);
        const double Move=Depth+Margin*Margin/(Depth+2.*Margin);
        return P+Normal*(Move*Blend*Influence);
    }

    template<class Scan>
    void SeatShin(const Scan& Skin,int i,TArray<FVector>& Pose,TArray<FVector>* Relief) const {
        const double Level=Skin.P[i].Z;
        const double Sleeve=FMath::SmoothStep(.09,.18,Level)*(1.-FMath::SmoothStep(.41,.555,Level));
        const FVector Original=Pose[i];
        const FVector Full=Relief?Original+(*Relief)[i]:Original;
        FVector EmptySeat=Fit(Original,Sleeve);
        FVector FullSeat=Relief?Fit(Full,Sleeve):EmptySeat;
        const double Stroke=FMath::Max((EmptySeat-Original)|Normal,(FullSeat-Full)|Normal);
        if(Stroke<=0.) return;

        // A common tangent can extend far beyond the side of a bent
        // hook. Only shorten its stroke if the entire welded fan at
        // both pressure endpoints clears the finite rod sideways.
        // Moving along Normal leaves that separating axis unchanged.
        const FVector Near=FMath::ClosestPointOnSegment(Original,A,B);
        const FVector Across=FVector::VectorPlaneProject(Original-Near,Normal).GetSafeNormal();
        const double Edge=FMath::Max(A|Across,B|Across)+Gap;
        double Room=FMath::Min(Original|Across,Full|Across)-Edge;
        for(int k=Skin.StretchOffset[i];Room>0.&&k<Skin.StretchOffset[i+1];++k) {
            const int j=Skin.StretchEdges[k].Vertex;
            const double Far=Relief?FMath::Min(0.,(*Relief)[j]|Across):0.;
            Room=FMath::Min(Room,(Pose[j]|Across)+Far-Edge);
        }
        if(Room>=Stroke) return;
        if(Room>0.) {
            const double Share=1.-Room/Stroke;
            EmptySeat=FMath::Lerp(Original,EmptySeat,Share);
            FullSeat=FMath::Lerp(Full,FullSeat,Share);
        }
        Pose[i]=EmptySeat;
        if(Relief) (*Relief)[i]=FullSeat-EmptySeat;
    }
};

// The initial contact fit and the later volume solve share the
// measured direction of free space. Prepare it once for this pose.
struct FRefillOutlet {
    FVector Carry,Directed;
    double Driving;
    FVector AxisOut;
    double Shared;
    static void NormalizeRoom(FVector& XX,FVector& XY) {
        const double TraceMoment=XX.X+XX.Y+XX.Z;
        XX=(XX-FVector(TraceMoment/3.))/FMath::Max(.16,TraceMoment);
        XY/=FMath::Max(.16,TraceMoment);
        // A long crack can have little room across it. Drive a fold
        // by the open section, using the products of transverse
        // variances. For unit-trace covariance C the steering tensor
        // 2(C-C*C) weights each pairwise gradient by twice the third
        // variance. A flat round disk keeps its full lateral response.
        // C = I/3 + D here. SlideArea projects away the identity term.
        const FVector Sq=XY*XY;
        const FVector Diagonal=XX*XX+FVector(Sq.X+Sq.Z,Sq.X+Sq.Y,Sq.Y+Sq.Z);
        const FVector Mixed=XY*FVector(XX.X+XX.Y,XX.Y+XX.Z,XX.X+XX.Z)+
            FVector(XY.Z*XY.Y,XY.X*XY.Z,XY.X*XY.Y);
        XX=XX*(2./3.)-Diagonal*2.;
        XY=XY*(2./3.)-Mixed*2.;
    }
    FVector SlideArea(FVector Axis,FVector XX,FVector XY) const {
        const FVector Area=XX*Axis+FVector(XY.X*Axis.Y+XY.Z*Axis.Z,
            XY.X*Axis.X+XY.Y*Axis.Z,XY.Y*Axis.Y+XY.Z*Axis.X);
        return FVector::VectorPlaneProject(Area,Axis)*(.86*Driving);
    }
    FRefillOutlet(FVector OpenSide,double Confinement,double Deficit) {
        const FVector Outlet=OpenSide.GetClampedToMaxSize(.73);
        Driving=FMath::Max(Deficit,Confinement);
        Carry=Outlet*(Confinement*.82+.32*Deficit);
        Directed=Outlet*(Driving+.51*Deficit);
        AxisOut=Outlet.GetSafeNormal();
        Shared=FMath::Min(Carry.Size(),Directed.Size());
    }
    FVector Refill(FVector Fibre,FVector Axis,FVector Spread,FVector Yield,FVector Retained,
                   double Mobility,double Pressure) const {
        const FVector Full=(Fibre*(.67+.27*Driving)+(Directed+Spread)*Mobility)*Pressure;
        if(Shared<=0.) return Full;
        // Debit only the part of the initial shear still present
        // after fitting the shoulder. A blocked stroke spends nothing.
        const double Paid=FMath::Min3(Shared*Mobility*Pressure,Yield|AxisOut,Retained|AxisOut);
        if(Paid<=0.) return Full;
        // Only positive overlap along the fibre can feed a second
        // axial stroke. Keep the perpendicular share on the flank.
        // Their combined correction cannot exceed the retained travel.
        const double Along=Axis|AxisOut;
        const FVector Flank=Axis-AxisOut*Along;
        return Full+(Flank-AxisOut*FMath::Max(0.,Along))*Paid;
    }
};

// Normal loading compresses a fibre most where it meets the face
// squarely. The displaced layer rounds the rim. On a hemisphere
// projected onto a disk, the area mean of cos^2(theta) is 1/2.
// Redistribute that thickness without changing its area mean.
struct FRefillThickness {
    static constexpr double RecessLimit=.56;
    static constexpr double Layer(double Compression) {return .092+.086*Compression;}
    double Rim=1.,Axial=0.;
    FVector Fibre=FVector::ZeroVector;
    double Ridge=0.;
    double At(const FVector& Axis) const {
        return Axial>0.?Rim-Axial*FMath::Square(Fibre|Axis):Rim;
    }
    static FRefillThickness Loaded(FVector Ray,double Rest,double Load) {
        const double Square=Ray.SizeSquared();
        if(Square<1.e-12) return {Rest,0.,FVector::ZeroVector};
        // A circular contact spreads laterally in two directions.
        // Share the strain between them instead of taking the full
        // normal displacement out of each radial strip.
        const double Lateral=.5*Load;
        // The same relief that reduces the recess behind a loaded
        // ridge remains available at the free edge of the survey.
        const double Rise=Load>0.?Layer(1.)*FMath::Clamp(1.-Rest,.0,RecessLimit):0.;
        return {Rest*(1.+.5*Lateral),Rest*Lateral/Square,Ray,Rise};
    }
    const FVector* Demand=nullptr;
    double Clip(const FVector& Normal,double H,double Limit,double Margin) const {
        // The soft layer responds to the requested pressure on this
        // face. Applying it to the last fitted height every frame
        // squeezes out the same tangent travel again. The moving ray
        // is still limited at its own height and never passes the face.
        const double Head=Demand?FMath::Max(H,FMath::Min(Limit,(*Demand|Normal))):H;
        return (Limit-Margin*Margin/(Head-Limit+2.*Margin))/H;
    }
    template<class FSlide,class FFit>
    FVector Advance(FVector Current,FVector Prior,FVector Refill,double Stroke,double Horizon,
                    FVector Axis,FSlide&& Slide,FFit&& Fit) const {
        // The loaded fibre must spend its stroke in an available
        // direction. A fixed slab can arrest the normal part first.
        const FVector Offered=Slide(Current,Refill);
        // Grant reach only. The slide, fitted stroke and common
        // pressure still determine how much tissue actually moves.
        Horizon+=Ridge;
        const FVector Head=(Current+Offered).GetClampedToMaxSize(Horizon);
        FRefillThickness Profile=*this;
        Profile.Demand=&Head;
        // The glancing share belongs to the whole pressure stroke.
        // Charging it against the retained motion on every tick makes
        // a resting fold contract as the frame rate goes up.
        const FVector Full=Head*Fit(Head,Profile)-Current;
        const double Outward=Full|Axis;
        if(Outward<=0.&&Prior.IsZero()) return FVector::ZeroVector;
        const double Share=Outward>0.?FMath::SmoothStep(0.,.32*Full.Size(),Outward):0.;
        const FVector Goal=Full*Share;
        if(FVector::DistSquared(Prior,Goal)<=Stroke*Stroke&&Share==1.) return Goal;
        // The path to a clear target can still cross a slab lip.
        // Keep the full pressure head while checking the actual step.
        const FVector Step=Prior+(Goal-Prior).GetClampedToMaxSize(Stroke);
        const FVector Desired=(Current+Step).GetClampedToMaxSize(Horizon);
        const FVector Motion=Desired*Fit(Desired,Profile)-Current;
        return (Motion|Axis)>0.?Motion:FVector::ZeroVector;
    }
};

// Project a finite load onto its supporting plane from the
// centre of the mantle. A ray beyond this footprint misses the
// entire solid. Ease the pressure there, leaving full clearance
// up to (and slightly beyond) the last ray through concrete.
struct FBearingPatch {
    // Folds advance with the driving scapula. Only the part stopped
    // by the trunk displaces neighbouring flesh. The normal fit
    // following this stroke still enforces clearance.
    template<class FWeight>
    static FVector DriveShoulder(FVector Point,FVector Axis,double Limit,FVector Fibre,double Thrust,FWeight&& BearingAt) {
        const double H=Point|Axis;
        const FVector Tangent=Point-Axis*H;
        const double Front=FMath::SmoothStep(.04,.64,H);
        const double Gliding=FMath::Min(1.,3.*Fibre.Size());
        const double Load=Gliding*Front*Thrust*(1.-FMath::SmoothStep(.34,1.12,Tangent.Size()));
        const double Drive=.258*Load;
        const double Stop=FMath::Clamp(H+Drive-Limit+.09,.0,Drive);
        double Turn=FMath::Max(.0,Stop*(1.-FMath::SmoothStep(.14,.83,Tangent.Size())));
        // A low rim can stop the chest without touching the higher
        // fibres. Use their position after the incoming drive, before
        // any reaction could carry them outside the bearing.
        if(Turn>0.) Turn*=BearingAt(Point+Axis*Drive,H+Drive);
        return Axis*Drive+(Tangent*1.93+FVector::UpVector*.44)*Turn;
    }

    // Transverse wrist travel available beyond the shoulder opening.
    static double WristWidth(double Depth,double Radius) {
        return Depth*FMath::Lerp(.12,1.42,FMath::SmoothStep(.39,1.81,Depth/Radius));
    }

    // The part of a stopped blow directed into the shoulder braces
    // the joint. Compare its free travel to the loaded pad diameter.
    static double BraceShare(FVector Kick,FVector Arm,double Seconds,double PadRadius) {
        const double Travel=FMath::Max(0.,-(Kick|Arm.GetSafeNormal()))*Seconds;
        return Travel>0.?Travel/(Travel+2.*PadRadius):0.;
    }

    // A moving face can still cover the whole pressure patch after
    // its fixings fail. Project the circular patch onto each local
    // axis. The bearing thickness must not count as lateral clearance.
    static bool Covers(const FBox& Bounds,FVector Centre,FVector Normal,double Width,
                       TConstArrayView<FVector2D> Outline={}) {
        const FVector Margin=Bounds.GetExtent()-(Centre-Bounds.GetCenter()).GetAbs();
        for(int i=0;i<3;i++) {
            const double Gap=Margin[i]+.001;
            if(Gap<0.||Gap*Gap<Width*Width*(1.-Normal[i]*Normal[i])) return false;
        }
        if(Outline.IsEmpty()) return true;
        // A fractured wall is a convex extrusion along X. Apply the
        // same disk projection to the cut edges, in physical units.
        const FVector Size=Bounds.GetSize(),At=Centre-Bounds.GetCenter();
        const FVector2D Span(Size.Y,Size.Z),Point(At.Y,At.Z);
        FVector2D A=(Outline.Last()-FVector2D(.5,.5))*Span;
        bool Left=false,Right=false;
        for(const auto& UV:Outline) {
            const FVector2D B=(UV-FVector2D(.5,.5))*Span;
            const FVector2D Edge=B-A;
            const double Length=Edge.Size();
            if(Length>.001) {
                const double Side=(Edge^(Point-A))/Length;
                Left|=Side>.001;
                Right|=Side<-.001;
                const double Dot=(Edge.X*Normal.Z-Edge.Y*Normal.Y)/Length;
                if((Left&&Right)||FMath::Square(FMath::Abs(Side)+.001)<Width*Width*(1.-Dot*Dot)) return false;
            }
            A=B;
        }
        return Left||Right;
    }

    // A free fragment loads the skin around its own footprint.
    // Keep full clearance inside the expanded hull bounds, then
    // spread the pressure into the adjacent tissue.
    static double LocalBend(const FBox& Bounds,FVector Point,double Width,double Depth,double Bend) {
        const double D2=Bounds.ComputeSquaredDistanceToPoint(Point);
        return FMath::Max(Depth,Bend)*(1.-FMath::SmoothStep(.0,Width*Width,D2));
    }

    // A knuckle can project onto the far side of a sill while the
    // whole blow clears its rim. The line to that knuckle suggests
    // a separating plane. Only accept it if the entire skin, including
    // the insertion, clears the expanded receiver on the same side.
    static bool ClearsRim(const FBox& Box,FVector Socket,FVector Knuckle,const TArray<FVector>& Skin) {
        const FVector Centre=Box.GetCenter();
        const FVector AcrossRim=FMath::ClosestPointOnSegment(Centre,Socket,Knuckle)-Centre;
        const double Edge=Box.GetExtent()|AcrossRim.GetAbs();
        if(AcrossRim.SizeSquared()<=Edge) return false;
        for(const FVector& P:Skin) if(((P-Centre)|AcrossRim)<=Edge) return false;
        return true;
    }

    FVector Across,Along;
    double Left=0.,Right=0.,Bottom=0.,Top=0.,Depth=0.;
    double LowSum=0.,HighSum=0.,LowDiff=0.,HighDiff=0.;
    double Softness=1.,FarCorner=0.;

    void Project(FVector Ray,FVector Axis) {
        const double H=Ray|Axis;
        FarCorner=FMath::Max(FarCorner,H);
        if(H<=0.) {
            Left=Bottom=LowSum=LowDiff=-1.e6;
            Top=Right=HighSum=HighDiff=1.e6;
            return;
        }
        const double U=(Ray|Across)/H,W=(Ray|Along)/H;
        Left=FMath::Min(Left,U);Right=FMath::Max(Right,U);
        Bottom=FMath::Min(Bottom,W);Top=FMath::Max(Top,W);
        LowSum=FMath::Min(LowSum,U+W);HighSum=FMath::Max(HighSum,U+W);
        LowDiff=FMath::Min(LowDiff,U-W);HighDiff=FMath::Max(HighDiff,U-W);
    }

    // Work in the same frame as the muscle. The closest point sets
    // the tangent, the eight corners bound the finite contact.
    bool Block(FVector Delta,FQuat Turn,FVector Half,double Reach,FVector& Axis) {
        const FVector Local=Turn.UnrotateVector(-Delta);
        const FVector Near=Turn.RotateVector(Local.BoundToBox(-Half,Half)-Local);
        Depth=Near.Size();
        if(Depth<1.e-5||Depth>Reach) return false;
        Axis=Near/Depth;
        Axis.FindBestAxisVectors(Across,Along);
        for(int i=0;i<8;i++) {
            const FVector Corner((i&1)?Half.X:-Half.X,(i&2)?Half.Y:-Half.Y,(i&4)?Half.Z:-Half.Z);
            Project(Delta+Turn.RotateVector(Corner),Axis);
        }
        Softness=.47;
        return true;
    }

    // Project the whole round segment. The closest point sets the
    // tangent plane. Perspective makes the distant end narrower.
    bool Shaft(FVector A,FVector B,double Radius,double Reach,FVector& Axis) {
        const FVector P=FMath::ClosestPointOnSegment(FVector::ZeroVector,A,B);
        const double D=P.Size();
        if(D<=Radius||D-Radius>=Reach) return false;
        Depth=D-Radius;
        Axis=P/D;
        Across=FVector::VectorPlaneProject(B-A,Axis).GetSafeNormal();
        if(Across.IsZero()) Axis.FindBestAxisVectors(Across,Along);
        else Along=Axis^Across;
        Left=Bottom=DBL_MAX;
        Right=Top=-DBL_MAX;
        for(FVector End:{A,B}) {
            const double H=End|Axis;
            const double X=End|Across;
            const double Width=Radius*(1.+FMath::Abs(X)/H)/(H-Radius);
            Left=FMath::Min(Left,X/H-Width);
            Right=FMath::Max(Right,X/H+Width);
            Bottom=FMath::Min(Bottom,-Width);
            Top=FMath::Max(Top,Width);
        }
        LowSum=Left+Bottom;HighSum=Right+Top;
        LowDiff=Left-Top;HighDiff=Right-Bottom;
        Softness=.59;
        return true;
    }
    static constexpr double Lip=.218,MaxWrap=.31;
    template<class FOutside>
    bool Misses(FVector Axis,FOutside Outside) const {
        if(Depth<=0.) return false;
        // Beyond the last corner, a miss stays a miss. Only round
        // segments and unbounded bearings need the full wrap envelope.
        const double Width=FarCorner>0.?LipWidth(FarCorner):(Lip+MaxWrap)*Softness;
        const double Margin=Width/Depth;
        if(Outside(Across-Axis*(Left-Margin))||Outside(Axis*(Right+Margin)-Across)||
            Outside(Along-Axis*(Bottom-Margin))||Outside(Axis*(Top+Margin)-Along)) return true;
        // The two diagonal projections in Weight have sqrt(2) times
        // the width. Bound those lips over the whole ray sector too.
        const double Slant=Margin/.7071067811865476;
        const FVector Sum=Across+Along,Diff=Across-Along;
        return Outside(Sum-Axis*(LowSum-Slant))||Outside(Axis*(HighSum+Slant)-Sum)||
               Outside(Diff-Axis*(LowDiff-Slant))||Outside(Axis*(HighDiff+Slant)-Diff);
    }
    static constexpr double InnerLip=.021;
    // Both empty and full pressure surfaces obey this work limit.
    // A sliding fold can retain its current indentation but cannot
    // deepen it unless the available fibre pull pays for the refit.
    template<class FFit,class FSeat>
    static FVector SlideFold(FVector Start,FVector Request,FVector Move,bool Calf,FFit&& Fit,FSeat&& Seat) {
        const FVector Proposed=Start+Move;
        const FVector Fitted=Proposed*Fit(Proposed);
        const FVector Change=Fitted-Start;
        if(Change.SizeSquared()<=(Change|Request)+1.e-12) return Fitted;
        const double Length=Start.Size();
        const double OldGap=Length*(1.-Fit(Start));
        const double NewGap=FVector::Distance(Proposed,Fitted);
        if(NewGap<=OldGap+1.e-7&&Move.SizeSquared()<=(Move|Request)+1.e-12) return Proposed;
        const FVector Ray=Start/FMath::Max(.001,Length);
        const double Inward=FMath::Clamp(-(Ray|Request),0.,Length);
        if(!Calf&&NewGap>OldGap+1.e-7) {
            // A glancing pull may not pay for a second radial fit.
            // The ball with the accepted slide as diameter contains
            // moves whose squared length is paid by that slide. Try
            // its innermost point before losing all tangential travel.
            const FVector Mid=Start+.5*Move;
            const FVector Eased=Mid-Mid.GetSafeNormal()*(.5*Move.Size());
            const FVector Slip=Eased-Start;
            const double Work=Slip|Request;
            if(Work>Inward*Inward&&Slip.SizeSquared()<=Work+1.e-12&&
               Eased.Size()*(1.-Fit(Eased))<=OldGap+1.e-7) return Eased;
        }
        if(Inward<=0.) return Start;
        Move=-Ray*Inward;
        if(Calf) Seat(Move);
        if(Move.SizeSquared()>(Move|Request)+1.e-12) return Start;
        const FVector Retracted=Start+Move;
        return Retracted.Size()*(1.-Fit(Retracted))<=OldGap+1.e-7?Retracted:Start;
    }
    double LipWidth(double Height) const {
        // A projected solid ends at its farthest corner. A longer
        // offered fold beyond that corner adds no material to wrap.
        const double Loaded=FarCorner>0.?FMath::Min(Height,FarCorner):Height;
        return Softness*(Lip+FMath::Clamp((Loaded-Depth)*.37,0.,MaxWrap));
    }
    double StopSlide(FVector From,FVector End,double Height,double Into,double Limit) const {
        const double Blocked=FMath::Min(Into,Height-Limit)*Weight(End,Height);
        if(Blocked<=0.||Depth<=0.) return Blocked;
        // Projecting an offered tip onto the tangent can move its ray
        // outside the bearing. The integral of the smoothstep lip is
        // its midpoint. Keep that width on the tangent, leaving the full
        // soft pressure law on the final radial fit. Use the widest wrap
        // on the path. Both ends must clear the same edge, so the whole
        // chord clears the face, including its half-pressure boundary.
        const double Outer=LipWidth(Height);
        const double Pad=.5*(InnerLip+Outer)/Depth;
        const double Begin=Height-Into,Seat=Height-Blocked;
        double Free=0.;
        auto Edge=[&](double A,double B,double Slope) {
            if(Slope<=0.) return;
            const double Gap=FMath::Min(A-Begin*Slope,B-Seat*Slope);
            if(Gap>Free*Slope) Free=Gap/Slope;
        };
        const double U=From|Across,W=From|Along;
        const double X=End|Across,Y=End|Along;
        Edge(U,X,Right+Pad);
        Edge(-U,-X,Pad-Left);
        Edge(W,Y,Top+Pad);
        Edge(-W,-Y,Pad-Bottom);
        const double Bias=Pad/.7071067811865476;
        Edge(U+W,X+Y,HighSum+Bias);
        Edge(-U-W,-X-Y,Bias-LowSum);
        Edge(U-W,X-Y,HighDiff+Bias);
        Edge(W-U,Y-X,Bias-LowDiff);
        return FMath::Max(.0,Blocked-Free);
    }
    double Weight(FVector Ray,double H) const {
        const double U=Ray|Across,W=Ray|Along;
        const double Edge=FMath::Max(FMath::Max(U-Right*H,Left*H-U),FMath::Max(W-Top*H,Bottom*H-W));
        const double Width=LipWidth(H);
        if(Edge*Depth>=Width*H) return 0.;
        // A fractured corner often leaves an open triangular
        // recess. Bound the projected hull in both diagonals as
        // well so a fold can occupy that space beside the stone.
        const double Sum=U+W,Diff=U-W;
        const double Oblique=FMath::Max(FMath::Max(Sum-HighSum*H,LowSum*H-Sum),
            FMath::Max(Diff-HighDiff*H,LowDiff*H-Diff));
        const double Distance=FMath::Max(Edge,.7071067811865476*Oblique);
        if(Distance<=0.) return 1.;
        // A long fold behind a thin brace has to bend around
        // the edge. Spread the compression into the surrounding
        // fascia in proportion to the blocked length. Keep the
        // actual face at full pressure across its entire footprint.
        return 1.-FMath::SmoothStep(InnerLip,Width,Distance*Depth/H);
    }
};
