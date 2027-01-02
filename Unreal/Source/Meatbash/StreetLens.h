#pragma once
#include "CoreMinimal.h"

struct FStreet;
struct FPart;
class UPrimitiveComponent;
struct FHitResult;
struct FMinimalViewInfo;
struct FCollisionQueryParams;

// Under a roof, the renderer holds the vertical field of view of this
// gate. Use the same bottom ray when evaluating a possible camera orbit.
namespace StreetLens {
    inline constexpr double WristBlend=.109, WristLead=.091;
    void IgnoreHeld(const FStreet& Street,FCollisionQueryParams& Query);
    FRotator FitLens(const FStreet& S,const FRotator& Framing,FVector Eye,FVector Root,double R,double LockArc,float Dt);
    TOptional<FVector> ClearRim(UWorld& World,FVector Pivot,FVector Eye,double Radius,
        const FHitResult& Stop,const FCollisionQueryParams& Query);
    struct FTrafficMark {FVector Roof; const TCHAR* Label;};
    TOptional<FVector> LockPoint(const FStreet& Street,TOptional<FTrafficMark>& Traffic);
    bool FeedingAtLock(const FStreet& Street,bool Visible);
    const TCHAR* ScoutTrail(const FStreet& Street);
    TOptional<FVector> GripPoint(const FStreet& Street);
    const TCHAR* HeldAction(const FStreet& Street);
    FString GripOffer(const FStreet& Street,UPrimitiveComponent* Item);
    struct FGripPreview {
        TWeakObjectPtr<UPrimitiveComponent> Item;
        int LastFrame=INDEX_NONE;
        double Since=0.;
        bool Ready(UPrimitiveComponent* Pick,int Frame,double Time);
    };
    TOptional<FVector> FallPoint(const FStreet& Street);
    struct FCabinetMark {
        FVector Point;
        const TCHAR* Label;
        const TCHAR* DropFirst=nullptr;
        FString Caption() const {
            return DropFirst?FString::Printf(TEXT("%s  /  K DROP %s FIRST"),Label,DropFirst):FString(Label);
        }
    };
    TOptional<FCabinetMark> CabinetMark(const FStreet& Street);
    bool CrawlLedge(const FStreet& Street,FVector From,FVector To,double Sweep);
    TOptional<FVector> CrawlPoint(const FStreet& Street,FString* Reason=nullptr);
    bool CrawlMark(const FStreet& Street,const FMinimalViewInfo& Eye,FVector Point);
    FString CrawlOrder(const FStreet& Street,TOptional<FVector>& Opening,bool* Headroom=nullptr);
    const TCHAR* PartLabel(const FPart& Piece);
    FString CrawlResult(const FStreet& Street,const TOptional<FVector>& ConfirmedOpening,bool Stand,bool* Lifting=nullptr);
    // Confirm the step or the room to stand. Report a newly blocked
    // stroke immediately and never keep drawing the previous arrow.
    struct FCrawlGuide {
        FVector Lane=FVector::ZeroVector,Bend=FVector::ZeroVector;
        int FirstKey=INDEX_NONE;
        double Since=0.,Last=0.,Seen=0.;
        FString Obstacle;
        bool Changing=false,Rising=false,Stand=false;
        float PreviousFold=0.f;
        bool Recovering=false;
        bool Finishing(const FStreet& S) const;
        FString Read(const FStreet& S,TOptional<FVector>& Opening);
    };
    FHitResult StrikeHit(const FStreet& Street);
    const TCHAR* GlassOrder(const FStreet& Street);
    TOptional<FVector> StrikeBearing(const FStreet& Street);
    bool GroundFirst(const FStreet& Street,const FHitResult& Stop);
    TOptional<FVector> StrikePoint(const FStreet& Street,const FHitResult& Hit,bool Loaded,const FMinimalViewInfo* Eye);
    FString CrawlWindup(const FStreet& Street,const FHitResult& Hit,bool& Ready);
    FString NoticeLine(const FStreet& Street);
    // A compass bearing around the player's feet. The visible lens
    // can lag the lock under an awning, especially during acquisition.
    inline FVector2D ThreatDirection(double LensYaw,FVector ToFoe) {
        const FVector Bearing=FRotator(0.,LensYaw,0.).UnrotateVector(ToFoe).GetSafeNormal2D();
        return FVector2D(Bearing.Y,-Bearing.X);
    }
    // Stay on the ray from screen centre, inside both rows of HUD.
    inline FVector2D ThreatHub(FVector2D Direction,double Width,double Height) {
        const FVector2D Centre(.5*Width,.5*Height);
        const double Scale=FMath::Max(FMath::Abs(Direction.X)/(.44*Width),FMath::Abs(Direction.Y)/(.355*Height));
        return Scale>UE_SMALL_NUMBER?Centre+Direction/Scale:Centre;
    }
    constexpr double LockRange=3.72;
    constexpr double LockOffset=.56;
    constexpr double FightArc=76.;
    // Signed side of the striking axis seen from the actual eye.
    // Zero means the two bodies overlap regardless of the lens yaw.
    inline double ProfileView(FVector Eye,FVector Body,FVector Foe) {
        const FVector Side=FVector::UpVector^(Foe-Body).GetSafeNormal2D();
        return Side|(Eye-Body).GetSafeNormal2D();
    }
    inline double FightOffset(double From,double HalfGap,double Bank) {
        const double Side=FMath::Sign(Bank);
        const double Space=Side*FMath::Clamp(Side*HalfGap,LockOffset,1.8);
        return FMath::Lerp(From,Space,FMath::Abs(Bank));
    }
    inline double OrbitStep(double Radius,double Dt) {return FMath::Max(420.,Radius*11.4)*Dt;}
    // At range, even a clear eye cannot follow a full lock turn in
    // one step. The chord of a yaw change spans 2 r sin(angle / 2).
    // Charge that travel once, using the last published horizontal arm
    // for both movement input and the lens fitted after body motion.
    constexpr double ShoulderTime=.2;
    inline double LockStep(FVector Subject,double Radius,double Dt,double Phase=1.) {
        // Bring automatic pan up to speed during the first half of
        // the shoulder change. Integrate the ramp over this frame
        // so a long tick can spend the rest of it at full speed.
        constexpr double Ramp=.5*ShoulderTime;
        const double Left=FMath::Max(0.,Ramp-ShoulderTime*Phase);
        const double Active=FMath::Min(Left,Dt);
        Dt-=Active*(Left-.5*Active)/Ramp;
        const double Diameter=2.*Subject.Size2D(),Travel=OrbitStep(Radius,Dt);
        if(Diameter<=Travel) return 280.*Dt;
        return FMath::Min(280.*Dt,2.*FMath::RadiansToDegrees(FMath::Asin(Travel/Diameter)));
    }
    // The close orbit can inherit the street view at this distance.
    constexpr double BurialRange(double Radius) {return 12.*Radius;}
    // At a steep pitch a turn in plan moves the fighter through a
    // smaller arc on screen. Solve the dot product of the sight rays
    // for the original 21 degree cone about the centre of the frame.
    inline double DuelYaw(double CentrePitch,double EyePitch) {
        const double A=FMath::DegreesToRadians(CentrePitch);
        const double B=FMath::DegreesToRadians(EyePitch);
        const double Side=FMath::Cos(A)*FMath::Cos(B);
        const double Need=FMath::Cos(FMath::DegreesToRadians(21.))-FMath::Sin(A)*FMath::Sin(B);
        return FMath::Max(21.,FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(Need/FMath::Max(1.e-6,Side),0.,1.))));
    }
    // Use spare horizontal field for the landing when the thrown object
    // and the carrier separate. Keep the near body's tangent in frame.
    inline double CarryYaw(double Distance,double Radius,double Share) {
        const double Rim=FMath::RadiansToDegrees(FMath::Asin(FMath::Min(1.,Radius/FMath::Max(1.,Distance))));
        return FMath::Lerp(21.,FMath::Max(21.,38.5-Rim),Share);
    }
    // Let the shoulder close the spare depth in the shot before
    // carrying the lens backward. A sidestep or a forward lunge
    // cannot push the eye away from the point of impact.
    inline FVector Recoil(FVector Motion,FVector Heading,double Spare) {
        const FVector Axis=Heading.GetSafeNormal2D();
        return Axis*FMath::Min(0.,(Motion|Axis)+FMath::Max(0.,Spare));
    }
    // The full boom has already cleared the physical lens. Leave
    // lateral room for the visible frame over the final metre.
    template<class Sweep>
    inline FVector FrameEnd(FVector Root,FVector Target,double Radius,bool Indoors,const Sweep& CastMargin) {
        const FVector Boom=Target-Root;
        if(Boom.SizeSquared()>FMath::Square(3.35*Radius)) {
            const FVector Near=Target-Boom.GetSafeNormal()*123.;
            const auto Stop=CastMargin(Near,Target,84.);
            if(Indoors&&Stop.bStartPenetrating&&Boom.SizeSquared()>FMath::Square(123.)) {
                // Inside a counter margin the initial-overlap location
                // advances with the requested boom. Retrace from the
                // shortest arm that uses this margin to find its entry.
                const double Start=FMath::Max(0.,3.35*Radius-123.);
                const auto Entry=CastMargin(Root+Boom.GetSafeNormal()*Start,Near,84.);
                if(Entry.bBlockingHit&&!Entry.bStartPenetrating) return Entry.Location;
            }
            if(Stop.bBlockingHit) return Stop.Location;
        }
        return Target;
    }
    inline double ThresholdEye(double Desired,double Root,double Through,double Casting) {
        const double High=FMath::Max(Desired,Root+131.);
        const double Sill=FMath::Clamp(Desired,Root+15.,FMath::Max(Root+15.,211.));
        // On recoil the chest can rise above the low entry limit.
        // Keep that limit through the opening, then clear the cases.
        const double Exit=FMath::Lerp(Sill,FMath::Min(211.,Sill),Casting);
        return FMath::Lerp(Exit,High,Through);
    }
    // Limit the change in apparent scale as a short boom clears the
    // doorway. Shrinking the arm to clear an obstacle remains immediate.
    inline double CastReach(double Before,double Wanted,double Dt) {
        return Before>0.?FMath::Min(Wanted,Before*FMath::Exp(.94*Dt)):Wanted;
    }
    inline double MealProfile(FVector ToEye,FVector ToFood) {
        // A low bite can sit behind the chest from above, even with
        // a clear side profile in plan. Compare both rays in space.
        const double Facing=ToEye.GetSafeNormal()|ToFood.GetSafeNormal();
        return 2.4*(1.-FMath::SmoothStep(-.56,.31,Facing))+.66*FMath::SmoothStep(.39,.95,Facing);
    }
    // The shallowest view over a vehicle is where the two sight lines
    // just clear their respective roof edges. The nearer fighter needs
    // a steeper ray, so the eye sits closer to that edge.
    inline TOptional<FVector> RoofCrossing(const FBox& Hull,FVector A,FVector B,double Reach,double BoomMargin,
                                           const FVector* Upper=nullptr) {
        const double Mid=Hull.GetCenter().Y,Half=Hull.GetExtent().Y;
        const double Left=A.Y-Mid,Right=B.Y-Mid;
        // The near ray must pass a swept sphere. Only the far eye line
        // uses the ordinary silhouette margin on its own.
        const double NearSide=Half+BoomMargin;
        if(Left*Right>=0.||FMath::Abs(Left)<=NearSide||FMath::Abs(Right)<=Half) return {};
        const double Roof=Hull.Max.Z+1.;
        const double RiseA=FMath::Max(0.,Roof+BoomMargin-A.Z)/(FMath::Abs(Left)-NearSide);
        const double RiseB=FMath::Max(0.,Roof-B.Z)/(FMath::Abs(Right)-Half);
        if(RiseA+RiseB<=0.) return {};
        double Across=FMath::Max(0.,((NearSide+Half)*RiseB-BoomMargin)/(RiseA+RiseB));
        double Top=Roof+BoomMargin+RiseA*Across;
        const double Ceiling=A.Z+2.*Reach;
        if(Top>Ceiling) {
            // Stay on the near swept tangent at the permitted height.
            // Keep the crossing only if the far shoulder can still
            // see over its own roof edge at that position.
            if(!Upper||RiseA<=0.||Ceiling<=Roof+BoomMargin) return {};
            const double FarSide=Upper->Y-Mid;
            if(Left*FarSide>=0.||FMath::Abs(FarSide)<=Half) return {};
            Across=(Ceiling-Roof-BoomMargin)/RiseA;
            if((Roof-Upper->Z)*(NearSide+Half-Across)>(Ceiling-Roof)*(FMath::Abs(FarSide)-Half)) return {};
            Top=Ceiling;
        }
        return FVector(A.X+FMath::Clamp(A.X-B.X,-Reach,Reach),
            Mid+FMath::Sign(Left)*(NearSide-Across),Top);
    }
    // A forecast can reserve the full traffic lane in a single frame
    // when recoil changes the player's velocity. Only body clearance
    // is an immediate minimum. Grow the additional room at the same
    // rate as the arm, so it cannot override the camera sweep and slew.
    inline double LaneClearance(double Radius,double Need,double Before,double Dt) {
        const double Body=Radius*2.49;
        const double Lane=FMath::Lerp(Body,Radius*4.81,Need);
        return FMath::Max(Body,CastReach(Before,Lane,Dt));
    }
    // Beyond a 38 degree split the carrying lens has to give up the
    // near shoulder or the leading edge of the load. Measure both rays
    // after the sweep, including the low eye forced under a lintel.
    inline FVector CastGap(FVector Eye,FVector Root,FVector Shoulder,FVector Load) {
        FVector Rim,Spine;
        FMath::SegmentDistToSegmentSafe(Eye,Load,Root,Shoulder,Rim,Spine);
        return Rim-Spine;
    }
    inline double CastLoss(FVector Eye,FVector Root,FVector Shoulder,FVector Load,double Radius) {
        const FVector Near=(Shoulder-Eye).GetSafeNormal(),Far=(Load-Eye).GetSafeNormal();
        const double Split=1.-FMath::Clamp(Near|Far,-1.,1.);
        const double Wide=FMath::Max(0.,Split-(1.-FMath::Cos(FMath::DegreesToRadians(38.5))));
        // The shoulder can block its own throw even on an open pavement.
        const double Blocked=FMath::Max(0.,.82*Radius-CastGap(Eye,Root,Shoulder,Load).Size());
        return 7.*Radius*Wide+2.*Blocked;
    }
    // A clear shoulder can still hide the belly behind a case or
    // interrupt the loaded arm. Treat each blocked silhouette as
    // worth one radius of local travel, not a cut across the room.
    template<class Ray>
    inline double CarryMask(FVector Eye,FVector Body,double Radius,TConstArrayView<FVector> Arm,const Ray& Hidden) {
        const FVector Low=Body+((Eye-Body).GetSafeNormal2D()*.61-FVector::UpVector*.51)*Radius;
        double Loss=Hidden(Eye,Low)?Radius:0.;
        for(const FVector& Point:Arm) if(Hidden(Eye,Point)) return Loss+Radius;
        return Loss;
    }

    // The carrier and the eye travel together relative to a passing
    // vehicle. Keep the two near silhouettes independent of the rival's
    // line of sight. A grip pressed against the side of the bus can
    // start inside its expanded bounds. Test from the visible rim.
    inline double GuardMask(FVector Eye,FVector Body,double Radius,TConstArrayView<FVector> Arm,
                            const FTransform& Local,const FBox& Hull,FVector Travel) {
        if(Arm.IsEmpty()||Radius<=0.) return 0.;
        const FVector Viewpoint=Local.TransformPosition(Eye);
        double Risk=0.;
        for(double T:{0.,.5,1.}) {
            const FVector Offset=Travel*T;
            const double Loss=CarryMask(Eye,Body,Radius,Arm,[&](FVector From,FVector To) {
                const FVector Rim=To+(From-To).GetClampedToMaxSize(.42*Radius);
                const FVector Start=Local.TransformPosition(Rim)+Offset,End=Viewpoint+Offset;
                return FMath::LineBoxIntersection(Hull,Start,End,End-Start);
            });
            Risk=FMath::Max(Risk,(1.-.52*T)*Loss/(2.*Radius));
            if(Risk>=1.) break;
        }
        return Risk;
    }

    inline double CityScale(double Radius) { return FMath::SmoothStep(108.,397.,Radius); }
    inline double OpeningPitch(double Pitch,double Radius) {
        return FMath::Lerp(Pitch,FMath::Min(Pitch,-28.),CityScale(Radius));
    }
    inline double ProbeRadius(double Radius) { return FMath::Clamp(Radius*.22,12.,27.); }
    inline double SightRadius(double Radius) { return FMath::Min(.08*Radius,6.); }
    inline FVector Shoulder(FVector Root,double Radius) { return Root+FVector::UpVector*(.48*Radius); }
    // Return from the feeding profile at a bounded rate. Length still
    // follows the growing animal, independent of the angular limit.
    inline FVector FeedingArm(FVector Before,FVector Desired,double Dt) {
        const double Length=Desired.Size();
        if(Before.IsNearlyZero()||Length<.001) return Desired;
        const FVector Axis=Before.GetSafeNormal();
        const FQuat Rotation=FQuat::FindBetweenNormals(Axis,Desired/Length);
        const double Angle=Rotation.GetAngle(),Travel=FMath::DegreesToRadians(82.)*Dt;
        if(Angle<=Travel) return Desired;
        return FQuat::Slerp(FQuat::Identity,Rotation,Travel/Angle).RotateVector(Axis)*Length;
    }
    // Reserve the pavement when the requested boom points back
    // across a tall vehicle. Shift the lane towards the open flank.
    inline double LaneReserve(double Offset,double HalfWidth,double Bearing,double& Slide) {
        const double Across=FMath::Abs(Offset)-HalfWidth;
        // Inside the projected width of the nose, crossing the centre
        // does not immediately put the boom on an open pavement.
        const double Out=FMath::Clamp(Offset/FMath::Max(HalfWidth,UE_DOUBLE_SMALL_NUMBER),-1.,1.);
        Slide=Out*FMath::Clamp(150.-Across,-74.,84.);
        return 1.-FMath::SmoothStep(.11,.49,Bearing*Out);
    }
    // When the rival occupies the lane between us and the camera,
    // find the pavement-side tangent in plan before lifting the eye.
    inline FVector LaneTangent(FVector Arm,FVector Away,FVector Rival,double Width) {
        const FVector Axis=Arm.GetSafeNormal2D();
        const FVector Side=(Away-Axis*(Away|Axis)).GetSafeNormal2D();
        const double Depth=Rival|Axis,Gap=-(Rival|Side);
        if(Depth<=0.||Gap>=Width||Gap<=-.35*Width||Side.IsNearlyZero()) return Arm;
        const double Span=FMath::Sqrt(Depth*Depth+Gap*Gap);
        const double Room=FMath::Asin(FMath::Min(1.,Width/Span))-FMath::Atan2(Gap,Depth);
        const double Fade=FMath::SmoothStep(-.35*Width,.18*Width,Gap)*FMath::SmoothStep(.0,.54*Width,Depth)*
            (1.-FMath::SmoothStep(Arm.Size2D(),Arm.Size2D()+Width,Depth));
        const double Shift=Fade*FMath::Min(Room,FMath::DegreesToRadians(43.));
        return (Axis*FMath::Cos(Shift)+Side*FMath::Sin(Shift))*Arm.Size2D()+FVector::UpVector*Arm.Z;
    }
    inline FVector Eye(FVector Root,double Radius,const FRotator& View,double Back,double Across) {
        const FVector Right=FRotator(0.,View.Yaw,0.).RotateVector(FVector::RightVector);
        return Root+FVector::UpVector*(.88*Radius)+Right*(Radius*Across)-View.Vector()*Back;
    }
    inline FVector ClearSignal(const FBox& Housing,FVector Root,FVector Target,bool Forecast) {
        // The broad approach zone steers the goal. Applying it
        // to the live eye as well made an orbit beside the light
        // fall more than a metre on leaving cover.
        if(Forecast&&Root.Z<Housing.Min.Z-60.) {
            const double Gap=FVector::Dist2D(Target,Housing.GetCenter());
            const double Ceiling=Housing.Min.Z-60.+FMath::Square(FMath::Max(0.,Gap-164.))/557.;
            Target.Z=FMath::Min(Target.Z,Ceiling);
        }
        if(FMath::Max(Root.Z,Target.Z)<Housing.Min.Z-18.) return Target;
        FVector At,Normal;
        float Fraction;
        if(FMath::LineExtentBoxIntersection(Housing,Root,Target,FVector(18.),At,Normal,Fraction)) Target=At;
        return Target;
    }
    constexpr float FOV=77.f;
    constexpr float Aspect=4.f/3.f;
    constexpr float MaxFOV=FOV+15.f;
    constexpr double CentreSlope=.39;
    inline double OrbitFOV(FVector Subject,double Radius) {
        const double Reach=Subject.Size()/FMath::Max(1.,Radius);
        // A low camera looking below a rolling beam can run out of
        // height even while the body sits on the horizontal centreline.
        // Compare both offsets in the same horizontal gate.
        const double Depth=Subject.X/FMath::Max(1.,Radius);
        const double Near=1.-FMath::SmoothStep(4.35,5.,Depth);
        const double Offset=FMath::Max(FMath::Abs(Subject.Y),Near*Aspect*FMath::Abs(Subject.Z));
        const double Side=FMath::SmoothStep(.25,.55,Offset/FMath::Max(1.,Subject.X));
        // A long boom can still crop the player when it looks down
        // past a canopy. Open the lens only beyond the vertical guide,
        // leaving the ordinary headroom for clearing a falling edge.
        const double Vertical=FMath::SmoothStep(CentreSlope,.55,FMath::Abs(Subject.Z)/FMath::Max(1.,Subject.X));
        return FOV+(MaxFOV-FOV)*FMath::Max3(1.-FMath::SmoothStep(2.35,4.35,Reach),Side,Vertical);
    }
    inline double HalfHeight() {return FMath::Tan(FMath::DegreesToRadians(FOV*.5))/Aspect;}

    constexpr double GuideInset=.25;
    // Leave the same clearance as a translated eye. A tangent to
    // the guide fails the strict containment test after projection.
    inline double LockRim(double Along,double Height) {
        const double Depth=FMath::Sqrt((Along*Along+Height*Height)/(1.+CentreSlope*CentreSlope));
        return FMath::RadiansToDegrees(FMath::Atan(FMath::Max(0.,CentreSlope-GuideInset/FMath::Max(1.,Depth))));
    }
    inline bool CoreFits(FVector Local,double Radius,double Gate) {
        const double Half=FMath::DegreesToRadians(.5*Gate);
        // A wide recovery lens may fit the silhouette, yet leave the
        // centre outside the normal guide when the lens closes.
        return Local.X*FMath::Sin(Half)-FMath::Abs(Local.Y)*FMath::Cos(Half)>=Radius&&
            FMath::Abs(Local.Y)+GuideInset<Local.X*FMath::Tan(FMath::DegreesToRadians(.5*FOV))&&
            FMath::Abs(Local.Z)<CentreSlope*Local.X;
    }
    // A railing can block the eye's orbit before the lock finishes
    // turning. Keep the part of the requested turn that this eye can
    // actually see. If neither bearing works, let the boom move.
    inline double VisibleTurn(FRotator Aim,double Prior,FVector Subject,double Radius) {
        auto Fits=[&](double Bearing) {
            FRotator Test=Aim;
            Test.Yaw=Bearing;
            const FVector Local=Test.UnrotateVector(Subject);
            return CoreFits(Local,Radius,OrbitFOV(Local,Radius));
        };
        if(Fits(Aim.Yaw)||!Fits(Prior)) return Aim.Yaw;
        double Clear=Prior,Miss=Prior+FMath::FindDeltaAngleDegrees(Prior,Aim.Yaw);
        for(int i=0;i<15&&FMath::Abs(Miss-Clear)>.01;++i) {
            const double Trial=(Clear+Miss)*.5;
            if(Fits(Trial)) Clear=Trial;
            else Miss=Trial;
        }
        return Clear;
    }
    // A post can arrest the eye while the lock keeps turning. Fit the
    // horizontal silhouettes from the eye the sweep actually reached.
    // Unwrap both bearings on the near fighter's side of the yaw seam.
    inline double LockYaw(const FRotator& View,FVector NearBody,double Radius,FVector Opponent,double OtherRadius,double Gate=FOV) {
        // A pitched lens sees more depth looking down onto the street.
        // Test the padded bodies against its actual side planes. A plan
        // view alone can reject a clear shot and undo a turn for one tick.
        const double Aim=View.Yaw;
        auto Fits=[&](FVector PlayerAt,FVector OtherAt,double Aperture) {
            const double Half=FMath::DegreesToRadians(.45*Aperture);
            const double Forward=FMath::Sin(Half),Side=FMath::Cos(Half);
            auto Inside=[&](FVector Local,double R) {
                return Local.X*Forward-FMath::Abs(Local.Y)*Side>=1.24*R;
            };
            return Inside(PlayerAt,Radius)&&Inside(OtherAt,OtherRadius);
        };
        if((Gate>FOV||View.Pitch!=0.)&&Fits(View.UnrotateVector(NearBody),View.UnrotateVector(Opponent),Gate))
            return Aim;
        // Keep the ordinary margins as the lens narrows.
        auto Room=[](FVector Offset,double R) {
            const double Width=FMath::Asin(FMath::Min(1.,1.24*R/FMath::Max(1.,Offset.Size2D())));
            return FMath::Max(.0,.45*FOV-FMath::RadiansToDegrees(Width));
        };
        const double A=FMath::FindDeltaAngleDegrees(Aim,NearBody.Rotation().Yaw);
        const double B=A+FMath::FindDeltaAngleDegrees(Aim+A,Opponent.Rotation().Yaw);
        const double BodyRoom=Room(NearBody,Radius),FoeRoom=Room(Opponent,OtherRadius);
        const double Left=FMath::Max(A-BodyRoom,B-FoeRoom);
        const double Right=FMath::Min(A+BodyRoom,B+FoeRoom);
        // In a narrow lane the padding no longer fits. Share the crop
        // between the two outlines before losing either centre.
        const double Core=.423*FOV;
        const double Split=FMath::Clamp(.5*(Left+Right),B-Core,B+Core);
        double Turn=Left<=Right?FMath::Clamp(.0,Left,Right):FMath::Clamp(Split,A-Core,A+Core);
        if(View.Pitch!=0.&&Radius>0.&&Turn!=0.) {
            // The plan view can swing far past a clear bearing when
            // looking down. Stop at the first fitting side plane. The
            // lens can narrow as the player returns towards the centre.
            auto FitsAt=[&](double Step) {
                FRotator Eye=View;
                Eye.Yaw+=Step;
                const FVector Body=Eye.UnrotateVector(NearBody);
                return Fits(Body,Eye.UnrotateVector(Opponent),OrbitFOV(Body,Radius));
            };
            if(FitsAt(Turn)) {
                double Miss=0.;
                for(int i=0;i<14&&FMath::Abs(Turn-Miss)>.01;++i) {
                    const double Test=(Turn+Miss)*.5;
                    if(FitsAt(Test)) Turn=Test;
                    else Miss=Test;
                }
            }
        }
        return Aim+Turn;
    }

    // Project the relative approach into the candidate view. A clear
    // pair of endpoints can still put one fighter directly in front
    // of the other halfway through the exchange.
    inline double CrossingMask(FVector Eye,FVector Delta,FVector Travel,double Width) {
        const FVector Axis=Eye.GetSafeNormal();
        const FVector Start=FVector::VectorPlaneProject(Delta,Axis);
        const FVector End=FVector::VectorPlaneProject(Delta+Travel,Axis);
        const double Gap=FMath::ClosestPointOnSegment(FVector::ZeroVector,Start,End).Size();
        return 1.-FMath::SmoothStep(.54*Width,1.12*Width,Gap);
    }

    // If the wide lens is tangent to a mast, the next orbit step
    // must clear that mast too. Work about the player's pivot. A step
    // of at most r sin(turn) cannot change its azimuth by more than
    // turn, even when the arm is steep and the ground radius is small.
    inline FVector MastStep(FVector From,FVector To,FVector Pole,double Travel,double Seconds) {
        const FVector Away=From-Pole,Delta=To-From;
        if(Away.SizeSquared2D()>110.*110.||Away.IsNearlyZero()) return From;
        const FVector Out=Away.GetSafeNormal2D();
        if((Delta|Out)>=0.) return From;
        const double Turn=FMath::DegreesToRadians(FMath::Min(11.,184.*Seconds));
        const double Budget=FMath::Min(Travel,From.Size2D()*FMath::Sin(Turn));
        // The post is vertical. Descending in place cannot free the
        // pan, and can hide the fighter behind the same passing roof.
        const FVector Side=FVector::UpVector^Out;
        return From+Side*FMath::Clamp(Side|Delta,-Budget,Budget);
    }

    // The automatic flank search translates the eye in world units.
    // On a short boom this can turn much faster than the target tracker.
    // Charge the player's step to the same pan, keeping height and reach.
    inline FVector FlankStep(FVector Last,FVector Wanted,double Seconds) {
        const double Change=FMath::FindDeltaAngleDegrees(Last.Rotation().Yaw,Wanted.Rotation().Yaw);
        const double Limit=Seconds*218.;
        if(FMath::Abs(Change)<=Limit||Last.SizeSquared2D()<1.) return Wanted;
        return Wanted.RotateAngleAxis(FMath::Clamp(Change,-Limit,Limit)-Change,FVector::UpVector);
    }

    // A vehicle can clear the orbit in one frame. Return toward
    // street level on the same arc as the lens, leaving the full
    // reach and horizontal bearing available to the lock.
    inline FVector Descend(FVector Last,FVector Wanted,double Seconds) {
        const double Floor=Last.Rotation().Pitch-78.*Seconds;
        FRotator Arm=Wanted.Rotation();
        if(Arm.Pitch>=Floor||Last.SizeSquared2D()<1.) return Wanted;
        Arm.Pitch=Floor;
        return Arm.Vector()*Wanted.Size();
    }

    // A straight shortcut around a blocked orbit can dive across
    // the player while still high above the road. Protect the yaw
    // radius throughout that chord. A compressed arm can slide out.
    inline bool DuelSlide(FVector From,FVector To,double Radius) {
        From.Z=To.Z=0.;
        const double Inner=FMath::Min(From.SizeSquared(),FMath::Square(Radius));
        return FMath::ClosestPointOnSegment(FVector::ZeroVector,From,To).SizeSquared()>=Inner;
    }

    // A shortened arm has no inward travel left. Spend the remaining
    // step along its tangent instead of waiting for the lane to widen.
    inline FVector SlideStep(FVector From,FVector To,double Radius) {
        if(DuelSlide(From,To,Radius)) return To;
        const FVector Out=From.GetSafeNormal2D();
        return To-Out*FMath::Min(0.,(To-From)|Out);
    }

    // Crossing the line of action stacks the fighters during the pan
    // even if the destination has a clear view. The arm orbits in yaw,
    // so only crossing the line along the shorter arc costs the shot.
    inline double FlankLoss(FVector From,FVector To,FVector Span,FVector Travel,double Width) {
        const FVector Lateral=(FVector::UpVector^Span).GetSafeNormal();
        // Lifting the boom over a roof does not shorten the pan back.
        // Price the actual yaw crossing while pitch changes independently.
        const double A=From.GetSafeNormal2D()|Lateral,B=To.GetSafeNormal2D()|Lateral;
        if(A*B>=0.) return 0.;
        const double Near=FMath::ClosestPointOnSegment(FVector::ZeroVector,Span,Span+Travel).Size();
        const double Crowd=1.-FMath::SmoothStep(1.34*Width,2.38*Width,Near);
        // Keep a useful side view. If we already look along the line,
        // either flank can recover the picture without a long detour.
        return Crowd*FMath::SmoothStep(.04,.48,FMath::Abs(A))*FMath::SmoothStep(.0,.32,FMath::Abs(B));
    }

    // Both endpoints can show the fist while the orbit hides it at
    // impact. Check where the pan crosses the strike's vertical plane.
    // All points are relative to the upper body.
    inline double WristMask(FVector From,FVector To,FVector Wrist,double Radius) {
        const auto Gap=[&](FVector Viewpoint) {
            return FMath::ClosestPointOnSegment(FVector::ZeroVector,Viewpoint,Wrist).Size();
        };
        double Clearance=Gap(To);
        const FVector Side=FVector::UpVector^Wrist;
        const double A=From|Side,B=To|Side;
        if(A*B<0.) Clearance=FMath::Min(Clearance,Gap(FMath::Lerp(From,To,A/(A-B))));
        return 1.-FMath::SmoothStep(.79*Radius,1.52*Radius,Clearance);
    }

    // Both fighters can be in frame while the nearer shoulder hides
    // the shield. Keep the grip and the plate visible on the way round.
    inline double ShieldMask(FVector From,FVector To,FVector Carrier,double Radius,
                             FVector Foe,double Other,FVector Grip,FVector Plate) {
        double Loss=0.;
        for(const FVector& Point:{Grip,Plate}) {
            const FVector Rim=Point+(To-Point).GetClampedToMaxSize(.42*Radius);
            Loss=FMath::Max3(Loss,WristMask(From-Carrier,To-Carrier,Rim-Carrier,Radius),
                WristMask(From-Foe,To-Foe,Rim-Foe,Other));
        }
        // The visible area between the guard and an approaching wrist
        // shrinks in proportion to the projected upright strike plane.
        const FVector Side=(FVector::UpVector^(Foe-Carrier)).GetSafeNormal();
        const double Across=FMath::Abs((To-Plate).GetSafeNormal()|Side);
        const double Near=FMath::Min(1.,(Radius+Other)/FMath::Max(1.,FVector::Distance(Plate,Foe)));
        return Side.IsNearlyZero()?Loss:FMath::Max(Loss,Near*(1.-Across));
    }

    // Bounds are in eye space (+X towards the street). The closest
    // point of an off-axis shoulder may be behind the eye, even when
    // the wrist reaches into the picture. Keep the whole interval that
    // can intersect a side of the frustum, including crossing triangles.
    inline double FirstDepth(const FBox& Bounds,double WidthRatio,double Rise,double Shake) {
        if(!Bounds.IsValid||Bounds.Max.X<2.) return DBL_MAX;
        const double Across=FMath::Max(Bounds.Min.Y,-Bounds.Max.Y);
        const double High=FMath::Max(Bounds.Min.Z-Rise,-Bounds.Max.Z)-Shake;
        const double First=FMath::Max3(Bounds.Min.X,Across/(HalfHeight()*WidthRatio),High/HalfHeight());
        return First<=Bounds.Max.X?First:DBL_MAX;
    }

    // A pedestal along screen up leaves every point at the same lens
    // depth. Use spare room below the feet to raise the bottom edge of
    // the near plane without changing the bearing or clipping the toes.
    inline double RiseBudget(double Radius,double Brace,double Threat,double Range,double Minimum) {
        // While descending from a wide view the floor can stop the
        // near plane a metre short of the core. Use the extra room
        // below it to raise the eye. Keep the centre inside the middle
        // half of the image. The live heel margin can reduce this again.
        const double Extra=FMath::Clamp(Range-2.*Minimum,0.,.5*Range)*HalfHeight();
        return FMath::Max(.43*Radius*Brace,Extra)*(1.-Threat);
    }

    inline double Pedestal(double Height,double Near,double PitchSin,double PitchCos,
                           double Spare,double Previous,double Dt,double Headroom=DBL_MAX) {
        const double Missing=Near*(PitchSin+HalfHeight()*PitchCos)-Height;
        const double Limit=FMath::Max(0.,Spare);
        const double Wanted=FMath::Clamp(Missing/FMath::Max(.01,PitchCos),0.,FMath::Min(Limit,Headroom));
        return FMath::Min(Limit,FMath::Lerp(Previous,Wanted,1.-FMath::Exp(-Dt*9.)));
    }

    // Use the same dolly limits to look one acceleration interval
    // ahead. The orbit needs that much notice to clear a rising slab.
    inline double TrackDistance(double Last,double Wanted,double Guard,double Seconds) {
        const double Speed=Wanted>Last?.78:.41;
        const double Shift=FMath::Loge(Wanted/Last)*(1.-FMath::Exp(-5.4*Seconds));
        const double Dolly=Last*FMath::Exp(FMath::Clamp(Shift,-Speed*Seconds,Speed*Seconds));
        return FMath::Max(Dolly,FMath::Min(Guard,Last*FMath::Exp(1.43*Seconds)));
    }

    // The projected foot and the far shoulder can leave opposite
    // edges of the frame even as the rival retreats. Solve
    // atan(Low / D) + atan(High / (D + Away)) = 2 atan(HalfSlope).
    inline double FarReach(double Want,double Away,double Height,double PlayerRadius,double OtherRadius,double HalfSlope) {
        const double Weight=FMath::SmoothStep(.41,2.38,Away/OtherRadius);
        if(Weight<=0.) return Want;
        const double Low=1.48*PlayerRadius,High=FMath::Abs(Height)+1.48*OtherRadius;
        const double Cot=(1.-HalfSlope*HalfSlope)/(2.*HalfSlope);
        const double Mid=.5*((Low+High)*Cot-Away);
        const double Fit=Mid+FMath::Sqrt(FMath::Max(0.,Mid*Mid+Low*(High+Away*Cot)));
        return FMath::Lerp(Want,FMath::Max(Want,Fit),Weight);
    }

    // At a depth of D - Front the bottom edge is this far above the floor:
    // Height + Front sin(pitch) - (D - Front) HalfHeight cos(pitch).
    // Solve for the first uphill view that fits. Recheck the silhouette
    // there because rotation also changes which shoulder is nearest.
    inline double FloorPitch(double Height,double Front,double D) {
        const double Drop=HalfHeight()*FMath::Max(0.,D-Front);
        const double Span=FMath::Sqrt(Front*Front+Drop*Drop);
        const double Angle=FMath::Atan2(Drop,Front)-FMath::Asin(FMath::Clamp(Height/FMath::Max(.001,Span),-1.,1.));
        return FMath::Clamp(FMath::RadiansToDegrees(Angle),0.,75.);
    }
}
