#include "Simulation.h"
#include "StreetLens.h"
#include "PhysicsEngine/BodySetup.h"
#include "GameFramework/PlayerController.h"
#include "Engine/GameViewportClient.h"
#include "InputKeyEventArgs.h"

const TCHAR* SkinBlocker(const FCreature&,V,V,double*);

void StreetLens::IgnoreHeld(const FStreet& Street,FCollisionQueryParams& Query)
{
    if(!Street.Held) return;
    Query.AddIgnoredComponent(Street.Held);
    if(const auto* Stock=Street.Displays.Find(Street.Held))
        if(Stock->MeshBody) Query.AddIgnoredComponent(Stock->MeshBody);
}

// Keep the solved giant and its published skin. Translate the diner's
// third landing and two courses to the measured station of the shoulder.
bool CheckTitanLanding(FStreet& Rig,UPrimitiveComponent* Deck)
{
    const auto& G=Rig.Player;
    const double R=G.Radius(),Back=2813.;
    const V Root=G.Pos(),Origin=Root-V(2069.88,-223.5,924.);
    auto* Wall=Rig.PrepareShape(TEXT("Cube"),TEXT("cement"),Origin+V(1710,-850,892),V(1760,40,940),Rot::ZeroRotator);
    auto Course=[&](int Floor) {
        return Rig.PrepareShape(TEXT("Cube"),TEXT("cement"),
            Origin+V(2150,-825,460.+Floor*940./3.),V(187,33,13),Rot::ZeroRotator);
    };
    auto* Sill=Course(1);
    auto* Upper=Course(2);
    auto* Landing=NewObject<Mesh>(Rig.Pawn);
    Landing->SetMobility(EComponentMobility::Movable);
    Landing->SetStaticMesh(Rig.Asset<UStaticMesh>(TEXT("/Game/Street/EscapeLanding")));
    Landing->SetWorldLocationAndRotation(Origin+V(1161,-764,471.+2.*940./3.),Rot(0.,90.,0.));
    for(auto* Member:{Wall,Sill,Upper,Landing}) Rig.Solid(Member,false);
    const auto Hit=Rig.Trace(Root+V(0.,6.,0.),Root-V(0.,12.,0.),R,G.Body,Deck);
    const V At=Hit.ImpactPoint,Axis=(Hit.Location-At).GetSafeNormal(),Mark=At+Axis*2.;
    const Rot Aim(-28.,16.,0.);
    const V Start=Origin+V(-736.93,-420.49,2269.55);
    TGuardValue<Rot> Input(Rig.View,Aim),Sight(Rig.Lens,Aim);
    TGuardValue<V> Place(Rig.Camera,Start);
    TGuardValue<double> Full(Rig.ArmFraction,1.),Trim(Rig.OrbitTrim,0.);
    FCollisionQueryParams Query;
    Query.AddIgnoredComponent(G.Body);
    const auto Gauge=FCollisionShape::MakeSphere(StreetLens::ProbeRadius(R));
    auto Clear=[&](V A,V B) {
        return !Rig.World->SweepTestByChannel(A,B,FQuat::Identity,ECC_Camera,Gauge,Query);
    };
    const V Pivot=StreetLens::Shoulder(Root,R);
    auto Visible=[&](V Eye) {
        const V Ray=Aim.UnrotateVector(Mark-Eye);
        if(Ray.X<=0.||FMath::Abs(Ray.Y)>.70*Ray.X||FMath::Abs(Ray.Z)>.39*Ray.X||
           ((Eye-At).GetSafeNormal()|Axis)<.10) return 0;
        int Count=0;
        for(double Span:{-1.,0.,1.}) {
            const V Sample=Mark+V::ForwardVector*(Span*.02*R);
            if(!Rig.Trace(Eye,Sample,0.,G.Body).bBlockingHit&&!SkinBlocker(G,Eye,Sample,nullptr)) ++Count;
        }
        return Count;
    };
    // The full flank takes two ordinary lateral steps. Check both booms
    // and both eye paths independently of the camera's choice.
    const V Vertical=Aim.RotateVector(Up);
    const V Wide=StreetLens::Eye(Root,R,Aim,Back,1.32)+Vertical*(R*(-.17-.88*Vertical.Z));
    const V Mid=(Start+Wide)*.5;
    const bool Path=V::Distance(Mid,Start)<=4.8*R/24.&&Clear(Pivot,Start)&&Clear(Pivot,Mid)&&
        Clear(Pivot,Wide)&&Clear(Start,Mid)&&Clear(Mid,Wide);
    const auto Cover=Rig.Trace(Start,Mark,0.,G.Body);
    const auto* Published=G.Hide->GetProcMeshSection(0);
    const bool Screened=Published&&G.Hide->IsVisible()&&Published->bSectionVisible&&!Published->ProcIndexBuffer.IsEmpty()&&
        Hit.IsValidBlockingHit()&&Hit.GetComponent()==Sill&&Axis.Z>.20&&
        Cover.GetComponent()==Landing&&Rig.Trace(Start,At,0.,G.Body).GetComponent()==Landing;
    const int Witness=Visible(Wide);
    int FirstClear=INDEX_NONE;
    bool Kept=true;
    double Peak=0.;
    for(int Step=0;Step<24;++Step) {
        const V Before=Rig.Camera;
        Rig.OrbitCamera(1.f/24,Back,V::ZeroVector);
        Peak=FMath::Max(Peak,V::Distance(Before,Rig.Camera)/R);
        Kept&=Clear(Before,Rig.Camera)&&Clear(Pivot,Rig.Camera)&&Rig.View.Equals(Aim,.0001)&&Rig.Lens.Equals(Aim,.0001);
        if(FirstClear==INDEX_NONE&&Visible(Rig.Camera)==3) FirstClear=Step+1;
    }
    const auto Focus=Rig.Trace(Rig.Camera,Rig.Camera+Rig.Lens.Vector()*12000.,0.,G.Body);
    Kept&=Focus.bBlockingHit&&Rig.SightAim(Root).Equals((Focus.ImpactPoint-Root).GetSafeNormal(),.001);
    const int Seen=Visible(Rig.Camera);
    UE_LOG(LogTemp,Display,TEXT("Landing sight hit %d path %d wide %d shown %d pan %.4f kept %d gap %.2f normal %s"),
        int(Screened),int(Path),Witness,Seen,Peak,int(Kept),V::Dist(Cover.ImpactPoint,Mark),*Axis.ToCompactString());
    for(auto* Member:{Wall,Sill,Upper,Landing}) Member->DestroyComponent();
    UE_LOG(LogTemp,Display,TEXT("Landing time first %d offset %.4f -> %.4f full %.4f"),
        FirstClear,Aim.UnrotateVector(Start-Root).Y/R,Aim.UnrotateVector(Rig.Camera-Root).Y/R,
        Aim.UnrotateVector(Wide-Root).Y/R);
    return Screened&&Path&&Witness==3&&Seen==3&&Peak<.23&&Kept&&FirstClear>0&&FirstClear<=2;
}

// A small load can be clear of the shoulder but hidden by the wrist.
// Slice the posed sleeve through the eye and the load once per step.
// Project its edges onto a lateral line at the eye. A few cm at the
// wrist may take several camera steps to clear.
struct FGripSight {
    V Centre=V::ZeroVector,Back=V::ZeroVector,Side=V::ZeroVector;
    double Low=0.,High=0.;
    void Read(Skin& Arm,V At,V Eye,V Right) {
        const auto* Sleeve=Arm.GetProcMeshSection(0);
        if(!Sleeve||!Sleeve->bSectionVisible) return;
        Centre=At;
        const double Range=V::Distance(Eye,At);
        if(Range<UE_SMALL_NUMBER) return;
        Back=(Eye-At)/Range;
        Side=V::VectorPlaneProject(Right,Back).GetSafeNormal();
        if(Side.IsZero()) return;
        const auto& Frame=Arm.GetComponentTransform();
        const V From=Frame.InverseTransformPosition(At);
        const V X=Frame.InverseTransformVectorNoScale(Back);
        const V Y=Frame.InverseTransformVectorNoScale(Side);
        const V N=X^Y;
        const auto& Points=Sleeve->ProcVertexBuffer;
        const auto& Id=Sleeve->ProcIndexBuffer;
        TArray<FVector2D,TInlineAllocator<128>> Sections;
        const double Depth=Range/Frame.GetScale3D().X;
        for(int i=0;i+2<Id.Num();i+=3) {
            V A=Points[Id[i+2]].Position-From;
            double Ha=A|N;
            FVector2D Edge[2];
            int Count=0;
            for(int j=0;j<3;++j) {
                const V B=Points[Id[i+j]].Position-From;
                const double Hb=B|N;
                if((Ha<0.)!=(Hb<0.)) {
                    const V P=FMath::Lerp(A,B,Ha/(Ha-Hb));
                    Edge[Count++]=FVector2D(P|X,P|Y);
                }
                A=B;Ha=Hb;
            }
            if(Count!=2) continue;
            // Keep the part of a crossing that lies between the load
            // and the eye, even when one end turns behind the load.
            if(Edge[0].X>Edge[1].X) Swap(Edge[0],Edge[1]);
            auto& Near=Edge[0];
            auto& Far=Edge[1];
            if(Far.X<=UE_SMALL_NUMBER||Near.X>=Depth) continue;
            if(Near.X<UE_SMALL_NUMBER)
                Near=FMath::Lerp(Near,Far,(UE_SMALL_NUMBER-Near.X)/(Far.X-Near.X));
            if(Far.X>Depth)
                Far=FMath::Lerp(Near,Far,(Depth-Near.X)/(Far.X-Near.X));
            const double L=Near.Y/Near.X,H=Far.Y/Far.X;
            if(H!=L) Sections.Add(FVector2D(FMath::Min(L,H),FMath::Max(L,H)));
        }
        Sections.Sort([](const auto& A,const auto& B){return A.X<B.X;});
        double Begin=DBL_MAX,End=-DBL_MAX;
        for(const auto& Span:Sections) {
            if(Span.X>End+UE_SMALL_NUMBER) {
                if(End>=0.) break;
                Begin=Span.X;
            }
            End=FMath::Max(End,Span.Y);
        }
        if(Begin<0.&&End>0.) { Low=Begin;High=End; }
    }
    double Loss(V Eye,double Radius) const {
        if(High<=Low) return 0.;
        const V Ray=Eye-Centre;
        const double D=Ray|Back,Y=Ray|Side;
        const double Step=FMath::Max(0.,FMath::Min(Y-Low*D,High*D-Y));
        return Step/(Radius+Step);
    }
};

// A grazing corner can block a wide boom without obscuring the
// subject. Try one lens radius towards the open side. Both the
// heading search and the eye must fit the whole camera there.
TOptional<FVector> StreetLens::ClearRim(UWorld& World,V Pivot,V Eye,double Radius,
    const FHitResult& Stop,const FCollisionQueryParams& Query)
{
    const double Width=ProbeRadius(Radius);
    if(!Stop.IsValidBlockingHit()||V::DistSquared(Stop.Location,Eye)<=Width*Width) return {};
    const V Out=V::VectorPlaneProject(Stop.Normal,(Eye-Pivot).GetSafeNormal()).GetSafeNormal();
    if(Out.IsZero()||World.SweepTestByChannel(Pivot,Eye,FQuat::Identity,ECC_Camera,
        FCollisionShape::MakeSphere(SightRadius(Radius)),Query)) return {};
    const V Open=Eye+Out*Width;
    if(World.SweepTestByChannel(Pivot,Open,FQuat::Identity,ECC_Camera,
        FCollisionShape::MakeSphere(Width),Query)) return {};
    return Open;
}

FRotator StreetLens::FitLens(const FStreet& S,const FRotator& Framing,FVector Eye,FVector Root,double R,double LockArc,float Dt)
{
    if(!S.Targeting()) return Framing;
    const auto& Foe=S.WatchingScout()?S.Scout:S.Rival;
    const V Subject=Root-Eye;
    const V Local=Framing.UnrotateVector(Subject);
    const double Gate=StreetLens::OrbitFOV(Local,R);
    // The rival can start behind the camera. Splitting the angle
    // from the displaced eye then chooses the opposite turn to the
    // player's lock. Follow the swept shoulder while the core fits.
    const bool Sweeping=!S.Held&&Dt>0.&&FMath::Abs(FMath::FindDeltaAngleDegrees(Framing.Yaw,S.LockBearing))>.001;
    if(Sweeping) {
        if(CoreFits(Local,R,Gate)) return Framing;
        // The last step can reach the silhouette before the lock.
        // Keep the part we can see. Switching back to the padded
        // fit here would unwind the previous step on a parked boom.
        Rot Edge=Framing;
        Edge.Yaw=VisibleTurn(Framing,S.Lens.Yaw,Subject,R);
        if(Edge.Yaw!=Framing.Yaw) return Edge;
    }
    const V Opponent=S.TrackedPosition()-Eye;
    const double Fit=LockYaw(Framing,Subject,R,Opponent,Foe.Radius(),Gate);
    Rot Result=Framing;
    Result.Yaw=Dt>0.?FMath::FixedTurn(S.Lens.Yaw,Fit,LockArc):Fit;
    if(!Sweeping) {
        if(Dt>0.) Result.Yaw=VisibleTurn(Result,S.Lens.Yaw,Subject,R);
        return Result;
    }
    // A small translation can also put the previous yaw just outside
    // the frame. Approach that tangent from the fitted side. Restoring
    // all the padding in a single step would reverse the next turn.
    Rot Prior=Framing;
    Prior.Yaw=S.Lens.Yaw;
    Prior.Yaw=VisibleTurn(Prior,Result.Yaw,Subject,R);
    if(Prior.Yaw!=S.Lens.Yaw) {
        const double Aperture=OrbitFOV(Prior.UnrotateVector(Subject),R);
        if(CoreFits(Prior.UnrotateVector(Opponent),Foe.Radius(),Aperture)) return Prior;
    }
    return Result;
}

// Measure in world centimetres, even on a scaled mesh. Only test
// triangles whose local bounds overlap the lens.
static double LensClearance(const FCreature& Player,V At,double Width)
{
    double Best=Width*Width;
    for(auto* Body:{Player.Hide,Player.Legs,Player.Tendon}) {
        if(!Body||!Body->IsVisible()||Body->Bounds.GetBox().ComputeSquaredDistanceToPoint(At)>=Best) continue;
        const FTransform& X=Body->GetComponentTransform();
        const V Here=X.InverseTransformPosition(At);
        const V Pad=X.GetScale3D().GetAbs();
        const FBox Around=FBox::BuildAABB(Here,V(Width)/Pad.ComponentMax(V(UE_SMALL_NUMBER)));
        for(int i=0;i<(Body==Player.Legs?2:1);++i) {
            const auto* MeshData=Body->GetProcMeshSection(i);
            if(!MeshData||!MeshData->bSectionVisible||!MeshData->SectionLocalBox.Intersect(Around)) continue;
            const auto& Buffer=MeshData->ProcVertexBuffer;
            const auto& Faces=MeshData->ProcIndexBuffer;
            for(int k=0;k+2<Faces.Num();k+=3) {
                const V A=Buffer[Faces[k]].Position,B=Buffer[Faces[k+1]].Position,C=Buffer[Faces[k+2]].Position;
                if(!Around.Intersect(FBox(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C)))) continue;
                const V P=(A-Here)*Pad,Q=(B-Here)*Pad,T=(C-Here)*Pad;
                if(((Q-P)^(T-P)).SizeSquared()<1.e-12) continue;
                Best=FMath::Min(Best,FMath::ClosestPointOnTriangleToPoint(V::ZeroVector,P,Q,T).SizeSquared());
            }
        }
    }
    return FMath::Sqrt(Best);
}

// Retract against the world immediately, then ease back out. The
// rotation stays on the mouse even when the arm has to shorten.
void FStreet::OrbitCamera(float Dt,double Back,V Motion)
{
    const V Root=Player.Pos();
    const double R=Player.Radius();
    struct FSplitLane { V Eye; Rot Aim; double Cost,Mask; };
    TArray<FSplitLane,TInlineAllocator<16>> SplitLanes;
    TOptional<V> SplitCentre;
    TOptional<V> KneeFocus;
    int KneeLeg=INDEX_NONE;
    bool KneeSearch=false,KneeOnly=false;
    TArray<FSplitLane,TInlineAllocator<8>> KneeLanes;
    // Change the rendered bearing on the same chord budget used by
    // the lock camera. Retain the full sweep and crop tests on each
    // intermediate view. The lock owns its own turn if reacquired.
    if(Targeting()||Dt<=0.) ExitPan=FVector2D::ZeroVector;
    Rot RenderAim=View;
    const bool FreeLock=Targeting()&&!Held&&!Strand.Stuck&&Strand.Grip<=0.&&!Counter.Turning();
    if(FreeLock) {
        RenderAim.Yaw-=StreetLens::FightArc*FightShoulder;
        // A short yaw turn isn't always a short trip for the eye. A
        // fighter beside a wall can cross behind us. A boom following
        // the nearer arc would have to pass through the player.
        const double Turn=FMath::FindDeltaAngleDegrees(Lens.Yaw,RenderAim.Yaw);
        if(FMath::Abs(Turn)>4.&&Tune.CameraPair>0.&&Dt>0.) {
            FCollisionQueryParams Lane(SCENE_QUERY_STAT(StreetFightArc),false);
            Lane.AddIgnoredComponent(Player.Body);
            Lane.AddIgnoredComponent((WatchingScout()?Scout:Rival).Body);
            const V Hub=StreetLens::Shoulder(Root,R);
            const auto Gauge=FCollisionShape::MakeSphere(R*.28);
            // A retreat pins the boom before the lock can finish
            // turning. Compare the first stretch of both paths against
            // the wall the back step is about to reach.
            const V Lead=(Motion*(.30/Dt)).GetClampedToMaxSize(1.35*R);
            auto ElbowRoom=[&](double Yaw) -> double {
                const Rot Pan(View.Pitch,Yaw,0.);
                const V DesiredEye=StreetLens::Eye(Root,R,Pan,StreetLens::LockRange*R,StreetLens::LockOffset);
                FHitResult Stop;
                if(World->SweepSingleByChannel(Stop,Hub+Lead,DesiredEye+Lead,FQuat::Identity,ECC_Camera,Gauge,Lane)&&
                   !Stop.bStartPenetrating) return Stop.Time;
                return 1.;
            };
            auto ArcCost=[&](double Arc) {
                const int N=FMath::CeilToInt(FMath::Abs(Arc)/30.);
                double Penalty=0.;
                for(int k=1;k<=N;++k) {
                    const Rot Pan(View.Pitch,Lens.Yaw+Arc*(k-.5)/N,0.);
                    const V End=StreetLens::Eye(Root,R,Pan,StreetLens::LockRange*R,StreetLens::LockOffset);
                    FHitResult Stop;
                    if(World->SweepSingleByChannel(Stop,Hub,End,FQuat::Identity,ECC_Camera,Gauge,Lane))
                        Penalty+=FMath::Square(1.-Stop.Time);
                }
                return FMath::Abs(Arc)*(1.+12.*Penalty/N);
            };
            const double FarArc=Turn-360.*FMath::Sign(Turn);
            if(FMath::Abs(Turn)>75.&&ArcCost(FarArc)+36.<ArcCost(Turn)) RenderAim.Yaw=Lens.Yaw+FMath::Sign(FarArc)*90.;
            const double Into=FMath::Clamp(FMath::FindDeltaAngleDegrees(Lens.Yaw,RenderAim.Yaw),-17.,17.);
            const double Ahead=ElbowRoom(Lens.Yaw+Into);
            if(Ahead<.85&&ElbowRoom(Lens.Yaw-Into)>Ahead+.14)
                RenderAim.Yaw=Lens.Yaw-Into;
        }
    } else FightShoulder=0.f;
    if(!ExitPan.IsZero()) {
        const double Angle=ExitPan.Size();
        const double Step=StreetLens::LockStep(V(V::Distance(Root,Camera+Motion),0.,0.),R,Dt);
        ExitPan*=FMath::Max(0.,1.-Step/Angle);
        RenderAim.Yaw+=ExitPan.X;
        RenderAim.Pitch=FMath::Clamp(View.Pitch+ExitPan.Y,-85.,85.);
    }
    const TGuardValue<Rot> Requested(View,RenderAim);
    Rot Framing=View;
    // A constrained eye can still be rounding a corner after the
    // requested lock has turned past it. Advance from the published
    // lens, so the carried eye cannot skip the rest of that arc.
    const double LockArc=Targeting()?StreetLens::LockStep(Root-(Camera+Motion),R,Dt,LockShoulder.Get(1.)):280.*Dt;
    if(Targeting()&&Dt>0.) Framing.Yaw=FMath::FixedTurn(Lens.Yaw,View.Yaw,LockArc);
    // Test the same fitted yaw that the player will see. The input
    // yaw can lead the locked camera by a whole turn step. Using it
    // to reject a clear view caused a cut during a fast crossing.
    auto FitLens=[&](V Eye) {return StreetLens::FitLens(*this,Framing,Eye,Root,R,LockArc,Dt);};
    const V Right=Up^Dir(Framing.Vector());
    V Pivot=StreetLens::Shoulder(Root,R);
    FCollisionQueryParams Query;
    Query.AddIgnoredComponent(Player.Body);
    StreetLens::IgnoreHeld(*this,Query);
    // Centre small prey over the folded core. Move to the outside of
    // the shoulder as the body grows to fill the centre of the frame.
    const double FreeShoulder=FMath::Lerp(.21,1.04,FMath::SmoothStep(23.,76.,R));
    // Carry only that offset through the switch. Compute the current
    // yaw and sweep the new boom on every frame, including reversals.
    const double ShoulderGoal=Targeting()?1.:0.;
    const double PreviousLock=LockShoulder.Get(ShoulderGoal);
    const double ShoulderPhase=Dt>0.f?FMath::Clamp(ShoulderGoal,PreviousLock-Dt/StreetLens::ShoulderTime,PreviousLock+Dt/StreetLens::ShoulderTime):ShoulderGoal;
    LockShoulder=ShoulderPhase;
    const double ShoulderMix=FMath::SmoothStep(0.,1.,ShoulderPhase);
    double Across=FMath::Lerp(FreeShoulder,StreetLens::LockOffset,ShoulderMix);
    const double City=StreetLens::CityScale(R);
    // Both views use the same flank bounds. A deep boom can return
    // around a corner while keeping the core in the central half.
    constexpr double FlankLimit=.89;
    const double OpenLimit=FMath::Clamp(.5*Back/R-1.,FlankLimit,1.32);
    // Looking down from the raised eye adds depth to the core. For a
    // loaded lip only, use that room out to the sphere's tangent in
    // the same half-width gate. A longer zoom adds no extra allowance.
    const double HalfDepth=FMath::Min(.5*Back/R,1.+OpenLimit)-.5*.88*Framing.Vector().Z;
    const double BearingLimit=FMath::Max(OpenLimit,HalfDepth-FMath::Sqrt(1.+.5*.5));
    V Pedestal=V::ZeroVector;
    if(City>0.&&Targeting()&&ShoulderMix<1.) {
        // The tall orbit can start over the spine or on either flank.
        // Spend this step's share of the remaining blend from the
        // published shoulder, including any previous obstruction.
        const double PriorMix=FMath::SmoothStep(0.,1.,PreviousLock);
        const double Offset=Lens.UnrotateVector(Camera+Motion-Root).Y/R;
        Across=FMath::Lerp(FMath::Clamp(Offset,-BearingLimit,BearingLimit),StreetLens::LockOffset,
            (ShoulderMix-PriorMix)/(1.-PriorMix));
    } else if(City>0.&&!Targeting()) {
        // A broad back hides the low edge of a glancing blow. Look
        // down the nearer flank as it approaches a wall. Equally close
        // walls cancel. The existing boom sweep still owns clearance.
        FHitResult LeftEdge,RightEdge;
        double RimSide=0.;
        auto Flank=[&](double Side,FHitResult& Edge) {
            const V From=Root+Up*(.28*R),Out=Right*Side;
            if(World->LineTraceSingleByChannel(Edge,From,From+Out*(1.55*R),ECC_Camera,Query))
                return Edge.bStartPenetrating?0.:(1.-FMath::SmoothStep(1.,1.55,Edge.Distance/R))*FMath::Max(.0,-(Out|Edge.ImpactNormal));
            // When the wall above a sill is gone, the flank ray can
            // pass above the last course. Probe the leading shoulder
            // below that ray as the giant turns into the exposed edge.
            if(!Player.UsesPads()||View.Pitch>=0.||Strand.Stuck||Strand.Grip>0.||(Player.Facing|Out)<=.48) return 0.;
            TArray<FHitResult> Lips;
            World->SweepMultiByChannel(Lips,Root,Root+Player.Facing*(.55*R),FQuat::Identity,
                ECC_Camera,FCollisionShape::MakeSphere(R),Query,FCollisionResponseParams(ECR_Overlap));
            double Nearest=DBL_MAX;
            for(const auto& Hit:Lips) {
                if(Hit.bStartPenetrating||Hit.Distance>=Nearest||Hit.ImpactPoint.Z<=Root.Z||Hit.ImpactPoint.Z>=From.Z||
                   (Hit.Normal|Out)>-.48||(Hit.Normal|Dir(View.Vector()))<=0.||!Hit.GetComponent()||
                   Hit.GetComponent()->GetCollisionResponseToChannel(ECC_Camera)!=ECR_Block) continue;
                Nearest=Hit.Distance;
                Edge=Hit;
            }
            if(Nearest==DBL_MAX) return 0.;
            RimSide=Side;
            return (1.-FMath::SmoothStep(.0,.55,Nearest/R))*-(Out|Edge.Normal);
        };
        const double LeftWall=Flank(-1.,LeftEdge),RightWall=Flank(1.,RightEdge);
        const double Bias=FlankLimit*(RightWall-LeftWall);
        // Ease the lateral offset in lens space. The previous mouse
        // rotation must not introduce a sideways kick on a fast turn.
        const V Last=Lens.UnrotateVector(Camera+Motion-Root)/R;
        const double Previous=FMath::Clamp(Last.Y,-BearingLimit,BearingLimit);
        const double Follow=1.-FMath::Exp(-6.*Dt);
        double SideGoal=Bias,PanFollow=Follow;
        if(Player.UsesPads()&&!Strand.Stuck&&Strand.Grip<=0.&&View.Pitch<0.) {
            // Look under the shoulder as the street narrows. Move the
            // eye in the lens plane, keeping aim and the mouse axes.
            const V Vertical=View.RotateVector(Up);
            const double High=.88*Vertical.Z;
            const double Narrow=FMath::SmoothStep(.12,.72,FMath::Max(LeftWall,RightWall))*
                FMath::SmoothStep(0.,18.,-View.Pitch);
            // A shallow aim across a narrow street needs to look
            // over the near shoulder. Lower the eye for downward
            // footing and overhead returns as the player looks down.
            const double RestLevel=FMath::Lerp(High,-.17,Narrow*FMath::SmoothStep(6.,17.,-View.Pitch));
            const double Level=FMath::Lerp(FMath::Clamp(Last.Z,FMath::Lerp(High,-.17,1.5),High),RestLevel,Follow);
            Pedestal=Vertical*(City*R*(Level-High));
            // The core ray can clear a corner while its projecting cap
            // covers a loaded pad. Keep as much of the near-side view
            // as still shows that contact and its outer edge.
            {
                // A foreground roof can cut across the lane even when
                // the street is equally wide on either side of the body.
                const bool Favoured=FMath::Abs(Bias)>.12;
                const V Out=Right*FMath::Sign(Bias);
                // When the animal turns across the lane, looking along
                // the near wall puts the parapet in front of the elbow.
                // Look across the paving instead. The original flank
                // still owns the pad and shoulder visibility tests.
                const double AcrossLane=FMath::SmoothStep(.48,.92,Player.Facing|Out);
                const double Offset=FMath::Lerp(Bias,-.82*Bias,AcrossLane);
                SideGoal=Offset;
                const auto& Facade=Bias<0.?LeftEdge:RightEdge;
                const bool Oblique=Favoured&&(Facade.ImpactNormal|Dir(View.Vector()))>.12;
                const V ApproachPoint=Oblique?Facade.ImpactPoint+Facade.ImpactNormal*(.08*R):V::ZeroVector;
                // A separate band under the flank ray can take the
                // shoulder first. Sweep in the direction of pressure,
                // so the closest edge need not be on the upper piece.
                FHitResult LipProbe;
                TOptional<V> LowerBearing;
                const bool Closing=(Player.Facing|Facade.ImpactNormal)<0.;
                if(Favoured&&RimSide*Bias>0.) LipProbe=Facade;
                else if(Favoured&&(Closing||Oblique)&&(Facade.ImpactNormal|Dir(View.Vector()))>0.) {
                    // A lower ledge can reach the sweep first, while
                    // the upper rim is taking the shoulder. Visit the
                    // camera blockers in order without stopping below it.
                    TArray<FHitResult> FlankHits;
                    World->SweepMultiByChannel(FlankHits,Root,Root-Facade.ImpactNormal*((1.55-FlankLimit)*R),
                        FQuat::Identity,ECC_Camera,FCollisionShape::MakeSphere(FlankLimit*R),Query,
                        FCollisionResponseParams(ECR_Overlap));
                    for(const auto& Hit:FlankHits) {
                        if(Hit.bStartPenetrating||!Hit.GetComponent()||
                           Hit.GetComponent()->GetCollisionResponseToChannel(ECC_Camera)!=ECR_Block) continue;
                        if(Hit.ImpactPoint.Z<=Root.Z) {
                            // A projecting sill can take the side load below
                            // the centre while the shoulder clears the wall.
                            // Keep the first rim in the contact band and
                            // continue looking for the upper bearing.
                            if(Oblique&&!LowerBearing.IsSet()&&Hit.ImpactPoint.Z<Root.Z-2.&&
                               Root.Z-Hit.ImpactPoint.Z<.46*R&&
                               ((Hit.ImpactPoint-Facade.ImpactPoint)|Facade.ImpactNormal)>-.08*R)
                                LowerBearing=Hit.ImpactPoint+(Root-Hit.ImpactPoint).GetSafeNormal()*2.;
                            continue;
                        }
                        if(!Closing) continue;
                        LipProbe=Hit;
                        break;
                    }
                }
                const bool HasLip=LipProbe.GetComponent()!=nullptr;
                const V Lip=LipProbe.ImpactPoint,Axis=(Root-Lip).GetSafeNormal();
                const bool Bearing=HasLip&&(Axis|Facade.ImpactNormal)>0.;
                // At a shallow angle the flank probe lands forward of
                // the shoulder. A return can hide the nearer bearing
                // while leaving that one point in full view.
                TOptional<V> NearEdge,LowerEdge;
                if(Oblique) {
                    const V FaceNormal=Facade.ImpactNormal;
                    const V Along=V::VectorPlaneProject(Dir(View.Vector()),FaceNormal).GetSafeNormal();
                    // A wall and the sill projecting from it may be
                    // separate pieces. Stay within the approach strip.
                    auto EdgeAt=[&](double Height,TOptional<V>& Edge) {
                        const V From=Root+(Height*Up-.30*Along)*R;
                        FHitResult NearFace;
                        if(World->LineTraceSingleByChannel(NearFace,From,From-FaceNormal*(1.55*R),ECC_Camera,Query)&&
                            !NearFace.bStartPenetrating&&NearFace.ImpactNormal.Equals(FaceNormal,.01)&&
                            FMath::Abs((NearFace.ImpactPoint-Facade.ImpactPoint)|FaceNormal)<.08*R)
                            Edge=NearFace.ImpactPoint+FaceNormal*2.;
                    };
                    // A projecting band hides the wall behind it. On a
                    // flush face the whole approach still needs to clear
                    // the return, including the edge behind the elbow.
                    if(Bearing&&((Lip-Facade.ImpactPoint)|FaceNormal)>2.) NearEdge=Lip+Axis*2.;
                    else EdgeAt(.28,NearEdge);
                    if(AcrossLane>0.) EdgeAt(-.28,LowerEdge);
                }
                // Compare endpoints at their settled height. Testing
                // the smoothed eye feeds the last lift back into the
                // choice and makes it hunt above and below a parapet.
                const V LowShift=Vertical*(City*R*(RestLevel-High));
                auto HiddenPoints=[&](double Side,double Lift=0.) {
                    const V At=StreetLens::Eye(Root,R,View,Back,Side)+LowShift*(1.-Lift);
                    // A low roof can fill the gap beside a clear shoulder.
                    // Trace the outside of that strip from the actual eye.
                    // Stop the wider rays before the contact zone, or the
                    // wall we want to see would repel the eye on approach.
                    const double Run=(Root-At)|Dir(View.Vector());
                    const double Foreground=1.-1.55*R/FMath::Max(Run,1.55*R);
                    int Score=0;
                    if(Oblique) {
                        // Measure the viewing angle at the masonry. The
                        // inset keeps the sight ray clear of the surface
                        // but makes a glancing view look too narrow.
                        const double Reveal=(At-Facade.ImpactPoint).GetSafeNormal()|Facade.ImpactNormal;
                        if(Reveal<.11) Score+=3;
                        if(World->LineTraceTestByChannel(At,ApproachPoint,ECC_Visibility,Query)) Score+=4;
                        if(NearEdge.IsSet()&&World->LineTraceTestByChannel(At,NearEdge.GetValue(),ECC_Visibility,Query)) Score+=2;
                    }
                    for(double Sign:{-1.,1.}) {
                        const V Edge=Root+(Up*.20+Right*(Sign*.88))*R;
                        if(World->LineTraceTestByChannel(At,Edge,ECC_Visibility,Query)) Score+=3;
                        // A free wrist is below the elbow and has no
                        // plant to warn us as the parapet passes it.
                        const V Wrist=Root+(Right*(Sign*.84)-Up*.68)*R;
                        if(World->LineTraceTestByChannel(At,Wrist,ECC_Visibility,Query)) Score+=2;
                        const V Outer=Edge+Right*(Sign*.55*R);
                        if(Foreground>0.&&World->LineTraceTestByChannel(At,FMath::Lerp(At,Outer,Foreground),ECC_Visibility,Query)) ++Score;
                    }
                    for(const auto& Leg:Player.Plants) {
                        const double SideOfLane=(Leg.Point-Root)|Right;
                        const V Outside=Favoured?Out:Right*FMath::Sign(SideOfLane);
                        if(!Leg.Floor.IsValid()||((Leg.Point-Root)|Outside)<R*.25) continue;
                        const V Pad=Leg.Point+Leg.Normal*(.10*R);
                        if(World->LineTraceTestByChannel(At,Pad,ECC_Visibility,Query)) Score+=2;
                        if(World->LineTraceTestByChannel(At,Pad+Outside*(.09*R),ECC_Visibility,Query)) ++Score;
                    }
                    // A railing can pass below the upper shoulder ray
                    // and above the wrist. Break ties with the actual
                    // lower face, keeping every existing sight priority.
                    const int Hidden=2*Score+int(LowerEdge.IsSet()&&World->LineTraceTestByChannel(
                        At,LowerEdge.GetValue(),ECC_Visibility,Query));
                    // A clear line down a facade can still leave the lens
                    // against the brick. Prefer more room on a clear flank
                    // without enlarging the probe used for actual travel.
                    if(Hidden||CameraLoad()) return 2*Hidden;
                    return int(World->OverlapBlockingTestByChannel(At,FQuat::Identity,ECC_Camera,
                        FCollisionShape::MakeSphere(.4*R),Query));
                };
                int Best=HiddenPoints(Offset);
                for(int Step=1;Favoured&&Best&&Step<=3;++Step) {
                    const double TestOffset=Offset*(1.-Step/3.);
                    const int Blocked=HiddenPoints(TestOffset);
                    if(Blocked<Best) {Best=Blocked;SideGoal=TestOffset;}
                }
                // Try both tangents before moving beyond the body.
                // A wider shot needs a clear path for the whole boom.
                const double First=Favoured?-FMath::Sign(Bias):Previous<0.?-1.:1.;
                for(double Reach:{FlankLimit,OpenLimit}) {
                    if(!Best) break;
                    for(double Side:{First,-First}) {
                        const double Open=Side*Reach;
                        const int Blocked=HiddenPoints(Open);
                        if(Blocked>=Best) continue;
                        if(Reach>FlankLimit&&World->SweepTestByChannel(Pivot,
                            StreetLens::Eye(Root,R,View,Back,Open)+LowShift,FQuat::Identity,
                            ECC_Camera,FCollisionShape::MakeSphere(StreetLens::ProbeRadius(R)),Query)) continue;
                        Best=Blocked;
                        SideGoal=Open;
                        if(!Best&&Reach>FlankLimit&&Oblique&&Open*Bias<0.) {
                            // A full return can put the broad shoulder between
                            // the eye and the break. Try the middle of the
                            // remaining interval only if the wall, both limbs
                            // and the approach stay as clear as the wide view.
                            const V FarEye=StreetLens::Eye(Root,R,View,Back,Open)+LowShift;
                            const double Margin=FMath::PointDistToSegment(Root,FarEye,ApproachPoint);
                            if(Margin<R) {
                                const double Inner=Side*(FlankLimit+Reach)*.5;
                                const V NearEye=StreetLens::Eye(Root,R,View,Back,Inner)+LowShift;
                                if(FMath::PointDistToSegment(Root,NearEye,ApproachPoint)>Margin&&!HiddenPoints(Inner)&&
                                   !World->SweepTestByChannel(Pivot,NearEye,FQuat::Identity,ECC_Camera,
                                       FCollisionShape::MakeSphere(StreetLens::ProbeRadius(R)),Query)) SideGoal=Inner;
                            }
                        }
                        if(!Best) break;
                    }
                }
                // Find the narrowest view of this bearing with enough
                // angular room for the lateral follow lag.
                auto OpenBearing=[&](V At,V Normal,V Shift,double Bound) {
                    double Good=-Bound*FMath::Sign(Bias),Bad=-Good;
                    for(int Cut=0;Cut<10;++Cut) {
                        const double Mid=.5*(Good+Bad);
                        const V Eye=StreetLens::Eye(Root,R,View,Back,Mid)+Shift;
                        if(((Eye-At).GetSafeNormal()|Normal)>=.115) Good=Mid;
                        else Bad=Mid;
                    }
                    return Good;
                };
                bool EdgeView=false;
                if(Bearing) {
                    auto ClearLip=[&](V At) {
                        return ((At-Lip).GetSafeNormal()|Axis)>=.11&&FMath::PointDistToSegment(Root,At,Lip)>R&&
                            !World->LineTraceTestByChannel(At,Lip+Axis*2.,ECC_Visibility,Query);
                    };
                    if(V::DistSquared(Root,Lip)>R*R&&
                       !ClearLip(StreetLens::Eye(Root,R,View,Back,SideGoal)+LowShift)) {
                        // A return can hide even a well angled contact.
                        // Try the same tangent below it, preserving the
                        // core, the visible feet and full boom clearance.
                        for(double Lift:{0.,-.5}) {
                            const V Shift=LowShift*(1.-Lift);
                            for(double Side:{OpenBearing(Lip,Axis,Shift,BearingLimit),First*OpenLimit}) {
                                const V Eye=StreetLens::Eye(Root,R,View,Back,Side)+Shift;
                                if(!ClearLip(Eye)||HiddenPoints(Side,Lift)>Best||
                                   World->SweepTestByChannel(Pivot,Eye,FQuat::Identity,ECC_Camera,
                                       FCollisionShape::MakeSphere(StreetLens::ProbeRadius(R)),Query)) continue;
                                SideGoal=Side;
                                Pedestal-=LowShift*(Lift*Follow);
                                EdgeView=true;
                                break;
                            }
                            if(EdgeView) break;
                        }
                    }
                    // The destination may be clear while the eased eye
                    // trails a turning sill behind a rail. Advance only
                    // as far as the accepted opening requires. The same
                    // lateral speed limit and swept boom apply below.
                    const double Span=SideGoal-Previous;
                    if(Span*Bias<0.&&V::DistSquared(Root,Lip)>R*R) {
                        const V Next=StreetLens::Eye(Root,R,View,Back,Previous+Span*Follow)+Pedestal;
                        if(((Next-Lip).GetSafeNormal()|Axis)<.11&&
                           ClearLip(StreetLens::Eye(Root,R,View,Back,SideGoal)+Pedestal)) {
                            const double Open=OpenBearing(Lip,Axis,Pedestal,BearingLimit);
                            PanFollow=FMath::Clamp((Open-Previous)/Span,Follow,1.);
                            EdgeView=true;
                        }
                    }
                }
                if(LowerBearing.IsSet()) {
                    // A fire escape can screen the blow during the ease
                    // into an otherwise clear orbit. Check the width of
                    // the break at the arriving eye. Spend only the same
                    // lateral travel as an upper bearing would allow.
                    const V Mark=LowerBearing.GetValue();
                    const V Along=(Up^Facade.ImpactNormal).GetSafeNormal()*(.02*R);
                    auto OpenRim=[&](V At) {
                        for(V Point:{Mark,Mark+Along,Mark-Along})
                            if(World->LineTraceTestByChannel(At,Point,ECC_Visibility,Query)) return false;
                        return true;
                    };
                    const double Span=SideGoal-Previous;
                    const V Next=StreetLens::Eye(Root,R,View,Back,Previous+Span*PanFollow)+Pedestal;
                    if(!OpenRim(Next)) {
                        const V EdgeEye=StreetLens::Eye(Root,R,View,Back,SideGoal)+Pedestal;
                        if(OpenRim(EdgeEye)&&!World->SweepTestByChannel(Pivot,EdgeEye,FQuat::Identity,ECC_Camera,
                            FCollisionShape::MakeSphere(StreetLens::ProbeRadius(R)),Query)) {
                            PanFollow=1.;
                            EdgeView=true;
                        }
                    }
                }
                // Between the two flank samples a face can be fully
                // visible to the lens but hidden by the moving back.
                // Find the tangent to the wall's viewing cone, keeping
                // both the lower course and the shoulder outside the core.
                if(!EdgeView&&NearEdge.IsSet()&&LowerEdge.IsSet()&&AcrossLane>0.) {
                    const V Normal=Facade.ImpactNormal;
                    const V Along=V::VectorPlaneProject(Dir(View.Vector()),Normal).GetSafeNormal();
                    const V Foot=Root+Normal*((Facade.ImpactPoint-Root)|Normal);
                    const V Course=Foot+R*(Along*.28+Up*.05);
                    const V Base=Foot+R*(Along*.10-Up*.28);
                    const V LowEye=StreetLens::Eye(Root,R,View,Back,SideGoal)+LowShift;
                    if(FMath::PointDistToSegment(Root,LowEye,Course)<R) {
                        const double Good=OpenBearing(Facade.ImpactPoint,Normal,.5*LowShift,OpenLimit);
                        const V HighEye=StreetLens::Eye(Root,R,View,Back,Good)+.5*LowShift;
                        if(FMath::PointDistToSegment(Root,HighEye,Course)>R&&
                           FMath::PointDistToSegment(Root,HighEye,Base)>R&&
                           !World->LineTraceTestByChannel(HighEye,Course+Normal*2.,ECC_Visibility,Query)&&
                           HiddenPoints(Good,.5)<=Best&&
                           !World->SweepTestByChannel(Pivot,HighEye,FQuat::Identity,ECC_Camera,
                               FCollisionShape::MakeSphere(StreetLens::ProbeRadius(R)),Query)) {
                            EdgeView=true;
                            SideGoal=Good;
                            Pedestal-=LowShift*(.5*Follow);
                        }
                    }
                }
                // A low roof may force the lens so far sideways that
                // the shoulder hides the far end of the break. Compare
                // the raised tangent at both ends of the contact strip.
                if(!EdgeView&&NearEdge.IsSet()&&AcrossLane>0.&&SideGoal*Bias<0.&&FMath::Abs(SideGoal)>=FlankLimit) {
                    const double Tangent=FMath::Sign(SideGoal)*FlankLimit;
                    const V Along=V::VectorPlaneProject(Dir(View.Vector()),Facade.ImpactNormal).GetSafeNormal();
                    const V Leading=Facade.ImpactPoint+(Along*.25-Up*.07)*R;
                    const V WideEye=StreetLens::Eye(Root,R,View,Back,SideGoal)+LowShift;
                    const V FromAbove=StreetLens::Eye(Root,R,View,Back,Tangent);
                    if(FMath::PointDistToSegment(Root,WideEye,Leading)<R&&
                       FMath::PointDistToSegment(Root,FromAbove,Leading)>R&&
                       World->LineTraceTestByChannel(StreetLens::Eye(Root,R,View,Back,Tangent)+LowShift,
                           NearEdge.GetValue(),ECC_Visibility,Query)&&
                       !World->LineTraceTestByChannel(FromAbove,NearEdge.GetValue()-Along*(.10*R),ECC_Visibility,Query)&&
                       HiddenPoints(Tangent,1.)<=Best&&
                       !World->SweepTestByChannel(Pivot,FromAbove,FQuat::Identity,ECC_Camera,
                           FCollisionShape::MakeSphere(StreetLens::ProbeRadius(R)),Query)) {
                        SideGoal=Tangent;
                        Pedestal+=Vertical*(City*R*Follow*(High-RestLevel)*AcrossLane);
                    }
                }
                // A freed mount no longer stops the boom. Keep its loaded
                // face on the open flank while it still faces the player.
                // A live sill and the existing print and body checks win.
                if(!EdgeView&&!CameraLoad()&&ReleasedBracket.Bearing.IsValid()) {
                    FHitResult Face;
                    const double Weight=ReleasedBracket.Follow(Time,Root,R,Face);
                    if(Weight>0.&&(Face.ImpactNormal|Dir(View.Vector()))>0.) {
                        const V Seat=Face.ImpactPoint,Normal=Face.ImpactNormal;
                        auto ClearSeat=[&](V Eye) {
                            return ((Eye-Seat).GetSafeNormal()|Normal)>=.11&&
                                FMath::PointDistToSegment(Root,Eye,Seat)>R&&
                                !World->LineTraceTestByChannel(Eye,Seat+Normal*2.,ECC_Visibility,Query);
                        };
                        const double Open=FMath::Sign(Right|Normal)*OpenLimit;
                        const V WideEye=StreetLens::Eye(Root,R,View,Back,Open)+Pedestal;
                        if(!ClearSeat(StreetLens::Eye(Root,R,View,Back,SideGoal)+Pedestal)&&
                           ClearSeat(WideEye)&&HiddenPoints(Open)<=Best&&
                           !World->SweepTestByChannel(Pivot,WideEye,FQuat::Identity,ECC_Camera,
                               FCollisionShape::MakeSphere(StreetLens::ProbeRadius(R)),Query)) {
                            SideGoal=FMath::Lerp(SideGoal,Open,Weight);
                            PanFollow=FMath::Max(PanFollow,Weight);
                        }
                    }
                }
            }
            // A single bracing forepaw can pass behind the chest even
            // with an unobstructed roof ray. Try the low centre of the
            // existing orbit only if it recovers the edge of that pad.
            if(Player.Plants.Num()==1) {
                const auto& Leg=Player.Plants[0];
                if((Leg.Index==6||Leg.Index==7)&&Leg.Floor.IsValid()) {
                    const double Rim=.10*R;
                    const V Pad=Leg.Point+Leg.Normal*Rim;
                    const V Perch=StreetLens::Eye(Root,R,View,Back,FMath::Lerp(Across,SideGoal,City))+
                        Vertical*(City*R*(RestLevel-High));
                    const V LowEye=StreetLens::Eye(Root,R,View,Back,Across*(1.-City))+
                        Vertical*(City*R*(-.17-High));
                    const double Room=FMath::PointDistToSegment(Root,Perch,Pad);
                    const double LowerRoom=FMath::PointDistToSegment(Root,LowEye,Pad);
                    const V Edge=Root+Up*(.20*R);
                    if(Room<R&&LowerRoom>Room&&LowerRoom+Rim>R&&
                       !World->LineTraceTestByChannel(LowEye,Pad,ECC_Visibility,Query)&&
                       !World->LineTraceTestByChannel(LowEye,Edge+Right*(.88*R),ECC_Visibility,Query)&&
                       !World->LineTraceTestByChannel(LowEye,Edge-Right*(.88*R),ECC_Visibility,Query)&&
                       !World->SweepTestByChannel(Pivot,LowEye,FQuat::Identity,ECC_Camera,
                           FCollisionShape::MakeSphere(StreetLens::ProbeRadius(R)),Query)) {
                        SideGoal=0.;
                        PanFollow=Follow;
                        Pedestal+=Vertical*(City*R*Follow*(-.17-RestLevel));
                    }
                }
            }
        }
        // A wide flank view can send the reticle through the wall
        // behind the hip. Check the wall from the body, even when
        // the eye is already outside it. Use the full shoulder reach
        // so the goal doesn't oscillate when the arm starts to move.
        if(Player.ShoulderOpen()>0.&&!CameraLoad()&&!Strand.Stuck&&Strand.Grip<=0.) {
            const V Ray=Framing.Vector();
            const V AimOffset=V::VectorPlaneProject(Up*(.88*R)+Pedestal,Ray);
            const V ForwardEdge=Root+AimOffset+Ray*(1.55*R);
            const V Wide=ForwardEdge+Right*(SideGoal*R);
            FHitResult NearWall;
            if(World->LineTraceSingleByChannel(NearWall,Root,Wide,ECC_Camera,Query)&&
               !NearWall.bStartPenetrating&&FMath::Abs(NearWall.ImpactNormal.Z)<.4) {
                const double Slide=Right|NearWall.ImpactNormal;
                if(FMath::Abs(Slide)>.25&&Slide*SideGoal<0.) {
                    const double Room=((NearWall.ImpactPoint-ForwardEdge)|NearWall.ImpactNormal)/(R*Slide);
                    const double TargetSide=FMath::Clamp(Room,-FlankLimit,FlankLimit);
                    SideGoal=FMath::Lerp(SideGoal,TargetSide,Player.ShoulderOpen());
                }
            }
        }
        const double Pan=FMath::Clamp((SideGoal-Previous)*PanFollow,-4.8*Dt,4.8*Dt);
        Across=FMath::Lerp(Across,Previous+Pan,City);
    }
    // Keep an oblique view of the weight-bearing elbow. The lateral
    // offset fades as the forepaws move onto the flat roof.
    const double Incoming=Strand.Stuck&&FMath::Abs(Strand.TipNormal.Z)<.4?
        FMath::SmoothStep(.13,.74,double(Time)-Strand.ContactAt)*
        (1.-FMath::SmoothStep(6.*R,14.*R,V::Dist(Strand.Handhold,Root))):0.;
    const double WallView=FMath::Max(Incoming,Strand.Grip);
    if(WallView>0.&&!Targeting()) {
        // Near a wall head-on, keep the same shoulder as the ordinary
        // chase camera. Offset along the plane of the lens so looking
        // around never changes the horizontal mouse ray.
        const double Side=FMath::Clamp((Right|Strand.WallNormal)*3.1-.78,-1.,1.);
        const double Climbing=WallView*(1.-FMath::Max(.0,Strand.ClimbNormal.Z));
        // A more oblique view leaves a strip of visible masonry
        // between the load-bearing toes and the trunk.
        Across=FMath::Lerp(Across,-3.92*Side,Climbing);
    }
    // Split the space between both bodies on the turning shoulder.
    if(FightShoulder!=0.f&&Targeting()&&!Held&&WallView<=0.) {
        const double HalfGap=.5*((TrackedPosition()-Root)|Right)/R;
        Across=StreetLens::FightOffset(Across,HalfGap,FightShoulder*ShoulderMix);
    }
    V Desired=StreetLens::Eye(Root,R,Framing,Back,Across)+Pedestal;
    const bool Guarding=Targeting()&&Held&&WallView<=0.;
    const auto Probe=FCollisionShape::MakeSphere(StreetLens::ProbeRadius(R));
    // The full flank is for a strike within reach. Over a long
    // approach keep the boom away from overhanging canvas and
    // leave the centre of the lane visible until the rival closes.
    const double GuardReach=Guarding?R+(WatchingScout()?Scout:Rival).Radius():R;
    const double Profile=Guarding?1.-FMath::SmoothStep(3.*GuardReach,5.5*GuardReach,V::Dist(Root,TrackedPosition())):0.;
    const V TravelEye=Desired;
    V GuardSide=V::ZeroVector;
    const V GuardHand=Guarding?Held->GetComponentTransform().TransformPosition(GripPatch):Root;
    bool BoxedGuard=false;
    if(Profile>0.&&((GuardHand-Root)|Framing.Vector())>R) {
        // Compare both shoulders before committing to a turn. A bus
        // close to one side can still leave the other side wide open.
        const V Core=Framing.UnrotateVector(Root-Desired);
        const V Side=Dir(Up^(GuardHand-Pivot));
        // Reserve the core here. The projected skin, including the
        // spread of the supporting feet, sets the final gate below.
        const double Width=FMath::Clamp(.733*Core.X-R,.0,.68*FMath::Max(.0,Core.X));
        const double Rise=FMath::Max(.0,.41*Core.X+Core.Z-1.53*R);
        const V Middle=Desired+Right*Core.Y+Framing.RotateVector(Up)*Rise;
        double Best=-DBL_MAX;
        BoxedGuard=Profile>=1.;
        for(double Sign:{1.,-1.}) {
            const V Eye=Middle+Right*(Width*Sign);
            FHitResult Stop;
            const V Clear=World->SweepSingleByChannel(Stop,Pivot,Eye,FQuat::Identity,ECC_Camera,Probe,Query)?
                V(Stop.Location):Eye;
            const double Gap=FMath::PointDistToSegment(Pivot,Clear,GuardHand);
            if(!Stop.bBlockingHit) BoxedGuard=false;
            const double Reach=V::Distance(Clear,Pivot);
            const double Score=FMath::Min(Gap,1.15*R)-.35*(Eye-Clear).Size()-
                .05*V::Distance(Camera+Motion,Clear);
            if(Score>Best&&Reach>1.46*R) {
                Best=Score;
                Desired=FMath::Lerp(TravelEye,Eye,Profile);
                GuardSide=Side*Sign;
            }
        }
    }
    // Keep an upward look above street spray without taking pitch
    // away from the mouse.
    Desired.Z=FMath::Max(Desired.Z,FMath::Min(R*.92,95.));
    // The camera probe has to start below a low lintel or signal.
    // The contact sphere always contains a safe point at the core.
    FHitResult Ceiling;
    if(World->SweepSingleByChannel(Ceiling,Root,Pivot,FQuat::Identity,ECC_Camera,Probe,Query)) Pivot=Root;
    // A ground-level eye cannot orbit under the street or below a
    // rooftop. Slide along the floor and put the targeting dot higher
    // in the frame. The player's aim keeps its full pitch range.
    if(View.Pitch>15.25) {
        const V Behind=Root+Right*(R*Across)-Dir(Framing.Vector())*Back;
        // At the lip the far eye can be over open air while the middle
        // of the arm crosses roof stone. Include the whole boom.
        double Height=Root.Z-Back;
        for(double U:{0.,.26,.53,.78,1.}) {
            FHitResult Floor;
            const V At=FMath::Lerp(Root,Behind,U);
            if(World->SweepSingleByChannel(Floor,At+Up*(R*.55),At-Up*Back,FQuat::Identity,ECC_Camera,Probe,Query)&&
                !Floor.bStartPenetrating&&Floor.ImpactNormal.Z>.5)
                Height=FMath::Max(Height,Floor.Location.Z+3.);
        }
        // Once the tendon takes weight, bring the lens up beside
        // the hips. Keep the actual mouse ray and the reticle aligned.
        // On the roof the near parapet must also clear the foot line.
        const double PullView=Strand.Stuck?FMath::SmoothStep(.11,.61,double(Time)-Strand.ContactAt):
            Strand.Peel*FMath::SmoothStep(.12,.48,double(Time)-Strand.ContactAt);
        const double Hanging=Strand.OverRim?1.:FMath::Max(Strand.Grip,PullView);
        if(Height>Root.Z-Back||Hanging>.0) {
            const double Limit=FMath::RadiansToDegrees(FMath::Atan2(Root.Z-Height,Back))+
                FMath::RadiansToDegrees(FMath::Atan2(FMath::Max(.0,Back*.398-1.6*R),Back));
            Framing.Pitch=FMath::Clamp(Limit,15.25,View.Pitch);
            // Keep the eye below a planted heel on a steep climb.
            // A flat shot from the height of the rump obscures the
            // last part of the leg even when the wire is clear.
            // The six-legged forms also need an open view beneath
            // the hip. The wire probes below decide how far the eye
            // can descend, for every body plan.
            double FootView=Strand.Grip*(1.-FMath::SmoothStep(.0,.56,Strand.ClimbNormal.Z));
            // Lower the eye only after the rear feet have passed
            // the support wires. Test the crossing in plan first.
            // A cable over the opposite street must not steer us.
            if(FootView>0.) for(const auto& Light:Crossings) {
                if(Light.Lamp||Light.Cables.IsEmpty()||V::DistSquared2D(Light.Base,Root)>
                    FMath::Square(1478.+Back+R*2.)) continue;
                for(int Row=0;Row<2;++Row) {
                    const V A=Light.CablePoint(Row,0.),B=Light.CablePoint(Row,1.);
                    V Bar,Sight;
                    FMath::SegmentDistToSegmentSafe(Flat(A),Flat(B),Flat(Root),Flat(Behind),Bar,Sight);
                    const double Near=1.-FMath::SmoothStep(.68*R,2.4*R,V::Dist(Bar,Sight));
                    if(Near<=0.) continue;
                    const double U=V::Distance(Flat(A),Bar)/FMath::Max(1.,V::Dist2D(A,B));
                    const double Z=Light.CablePoint(Row,FMath::Clamp(U,.0,1.)).Z;
                    const double Gap=Root.Z-Z-V::Distance(Flat(Root),Sight)*.41;
                    FootView=FMath::Min(FootView,1.-Near*(1.-FMath::SmoothStep(.81*R,2.17*R,Gap)));
                }
            }
            // Look up under the folded knee once the trunk starts
            // carrying weight. Preserve the player's pitch on clear
            // ascents. Give cables the larger clearance while swinging.
            const double Braced=FMath::SmoothStep(.42,.98,Strand.Grip);
            // Once the heel is on the wall, looking up from below
            // puts the shoulders directly behind the haunches. Keep
            // a low-angle view for the cast, then raise the eye to
            // show the bearing forearm beside the chest.
            if(Player.UsesPads()) FootView*=1.-Braced;
            const double Clear=FMath::Max(15.25,View.Pitch-(1.-FootView)*(21.+2.5*Braced));
            const double AimPitch=FMath::Lerp(double(View.Pitch),Clear,Hanging);
            Framing.Pitch=FMath::Min(double(Framing.Pitch),AimPitch);
            const double ShoulderRoom=Strand.OverRim?.85*R:.0;
            // The unblocked camera describes an arc, not a constant
            // horizontal offset. Meet that arc continuously on release.
            const double Look=FMath::DegreesToRadians(AimPitch);
            const double Stretch=FMath::Lerp(FMath::Cos(Look),1.,Hanging*(1.-.86*FootView));
            // See the bearing side of the ladder above the cable
            // before lowering the eye for the next stroke. An eye
            // below the wires can only see the creature's back.
            const double AboveLine=Braced*(1.-FootView)*FMath::SmoothStep(-1.3,-.08,Player.LastSpeed.Z/R);
            // A long chassis hides the forward anchor behind the upper
            // shoulder. Drop the eye within the existing pitch gate while
            // standing on the wall. A wire or the roof cancels this drop.
            const double Under=!Player.UsesPads()?FootView*FMath::SmoothStep(.25,.62,Look):0.;
            const double Rise=R*(.88-.56*FootView)-Back*Stretch*FMath::Tan(Look)-
                Under*Back*.24/FMath::Max(.72,FMath::Cos(Look));
            Desired=Behind+Dir(Framing.Vector())*(Back*(1.-Stretch))+
                Up*FMath::Max(Height-Root.Z+ShoulderRoom,FMath::Lerp(Rise,FMath::Max(Rise,.36*R),AboveLine));
        }
    }
    // The projected boom can clear the lip in one frame. Filter
    // only the elevation correction. Apply mouse input immediately
    // so a lowering sightline cannot kick up as a heel comes free.
    const double PriorTrim=OrbitTrim;
    const double Wanted=View.Pitch-Framing.Pitch;
    const double MaxTrim=FMath::Max(.0,View.Pitch-15.25);
    OrbitTrim=FMath::Clamp(FMath::Clamp(Wanted,OrbitTrim-42.*Dt,OrbitTrim+74.*Dt),.0,MaxTrim);
    Framing.Pitch=View.Pitch-OrbitTrim;
    if(FMath::Max(Desired.Z,Root.Z)>389.&&Desired.Z<605.&&Root.Z<520.) for(const auto& Light:Crossings) {
        if(Light.Lamp||Light.Slots.IsEmpty()||V::DistSquared2D(Light.Base,Root)>2200.*2200.) continue;
        // The poles support two sagging cables and a horizontal arm.
        // Ease the eye underneath as the boom crosses the junction.
        // Only steer within the available framing room above the player.
        auto Under=[&](V Span,double Height) {
            const V Nearest=Light.Base+Span*FMath::Clamp(((Desired-Light.Base)|Span)/Span.SizeSquared(),0.,1.);
            const double Gap=V::Dist2D(Desired,Nearest);
            const double Limit=Light.Base.Z+Height+FMath::Square(FMath::Max(0.,Gap-88.))/510.;
            Desired.Z=FMath::Min(Desired.Z,FMath::Max(Limit,Root.Z+R*.88-Back*.22));
        };
        Under(-(Up^Light.Outward)*1020.,506.);
        if(!Light.Cables.IsEmpty()) Under(-Light.Outward*1478.,526.);
    }
    auto Sweep=[&](V Goal) {
        FHitResult Hit;
        World->SweepSingleByChannel(Hit,Pivot,Goal,FQuat::Identity,ECC_Camera,Probe,Query);
        return Hit.bBlockingHit?Hit.Location:Goal;
    };
    // A close mast can pass between the shoulder and the lens as
    // the player drops. Evaluate full length alternatives before
    // retracting the boom. A high path can cross over the signal
    // arm before the body reaches it, preserving the mouse rotation.
    // A hand can still be carrying the body over a high parapet
    // after the whole boom has risen above the signal cables.
    const bool BearingView=Strand.Grip>.05;
    TArray<TPair<V,V>,TInlineAllocator<40>> Steel;
    if(!Targeting()&&Root.Z>R*1.6&&(Root.Z<1200.||BearingView)) {
        const V Travel=Player.Body->GetPhysicsLinearVelocity()*.144;
        const double Margin=FMath::Min(123.,R*1.04);
        // A signal can cross the shot even when its post is on the
        // far kerb. Include the sagging wires, arm and diagonal stay
        // of each nearby crossing. Rank a single unobstructed view.
        // A pair of cables is a single crossing for the camera.
        // Steer before the first wire, then keep the same shoulder
        // until there is room for the lens to leave past both wires.
        const V Velocity=Player.Body->GetPhysicsLinearVelocity();
        const double EyeRoom=FMath::Clamp(.83*R,54.,105.);
        V Bank=V::ZeroVector;
        double ShiftToBank=0.;
        for(const auto& Light:Crossings) {
            if(Light.Lamp||Light.Slots.IsEmpty()||V::DistSquared2D(Light.Base,Root)>FMath::Square(1478.+Back+Margin)) continue;
            auto Include=[&](V A,V B) {
                V OnBar,OnShot;
                FMath::SegmentDistToSegmentSafe(A,B,Root,Desired,OnBar,OnShot);
                if(V::DistSquared(OnBar,OnShot)<FMath::Square(2.18*Margin+Travel.Size()))
                    Steel.Emplace(A,B);
            };
            const V Rail=Light.ArmPivot();
            Include(Light.Base,Light.Base+Up*796.);
            const V Side=Up^Light.Outward;
            const FQuat Bend=FQuat::MakeFromRotationVector(Light.Flex);
            const auto Shift=[&](V At){return Rail+Bend.RotateVector(At-Rail);};
            Include(Rail,Shift(Rail-Side*1020.));
            Include(Rail+Up*122.,Shift(Rail-Side*838.));
            if(Light.Cables.IsEmpty()) continue;
            const double Leading=(Root+Flat(Velocity)*.20-Light.Base)|Side;
            const V Away=Leading<0.?-Side:Side;
            const double Core=(Root-Light.Base)|Away;
            const double Cut=(Root-Desired)|Away;
            if(FMath::Abs(Leading)>.5*R&&Cut>0.) {
                // Work in the projection of the boom onto the actual
                // span. A cable beyond either endpoint cannot steer it.
                const V Shot=FMath::Lerp(Root,Desired,FMath::Clamp(Core/Cut,0.,1.));
                const double U=((Light.Base-Shot)|Light.Outward)/1478.;
                if(U>=0.&&U<=1.) {
                    const V Lower=Light.CablePoint(0,U),Upper=Light.CablePoint(1,U);
                    const double Needed=EyeRoom+FMath::Max((Lower-Desired)|Away,(Upper-Desired)|Away);
                    const double Lead=FMath::Clamp(.21+Needed/FMath::Max(420.,11.4*R),.20,.72);
                    const double NextZ=Shot.Z+Lead*Velocity.Z;
                    const double Lo=FMath::Min(Lower.Z,Upper.Z),Hi=FMath::Max(Lower.Z,Upper.Z);
                    const bool Enters=FMath::Min(Shot.Z,NextZ)<Hi+R*1.42&&FMath::Max(Shot.Z,NextZ)>Lo-R*1.31;
                    const double Prior=(Camera-Light.Base)|Away;
                    const double Along=FMath::Clamp(((Light.Base-Camera)|Light.Outward)/1478.,0.,1.);
                    const bool Leaving=Prior>0.&&Prior<EyeRoom*1.35&&Camera.Z>Light.CablePoint(0,Along).Z-EyeRoom&&
                        Camera.Z<Light.CablePoint(1,Along).Z+EyeRoom;
                    // While ascending, the upper route can clear both
                    // wires before a sideways detour would be complete.
                    const bool Above=Strand.Grip>.42&&Velocity.Z>0.&&Shot.Z>Hi-.09*R&&NextZ>Hi+.5*R;
                    if(!Above&&(Enters||Leaving)&&Needed>ShiftToBank) {Bank=Away;ShiftToBank=Needed;}
                }
            }
            for(int Row=0;Row<2;Row++) {
                V Last=Light.CablePoint(Row,0.);
                for(int k=1;k<=14;k++) {
                    const V Next=Light.CablePoint(Row,k/14.);
                    Include(Last,Next);
                    Last=Next;
                }
            }
        }
        if(!Steel.IsEmpty()||ShiftToBank>0.||BearingView) {
            auto Loss=[&](V At,V Offset) {
                auto Crowding=[&](V A,V B) {
                    V OnRay,OnBar;
                    FMath::SegmentDistToSegmentSafe(Root+Offset,At+Offset,A,B,OnRay,OnBar);
                    const double Radius=FMath::Max(18.,Margin*(1.-V::Dist(OnRay,Root+Offset)/Back));
                    return FMath::Max(0.,Radius+12.-V::Dist(OnRay,OnBar));
                };
                double Worst=0.;
                for(const auto& Bar:Steel) Worst=FMath::Max(Worst,Crowding(Bar.Key,Bar.Value));
                return Worst;
            };
            const V Ideal=Desired;
            auto Rank=[&](V At) {
                const V Clear=Sweep(At);
                const V Local=Framing.UnrotateVector(Root-Clear);
                // An oblique camera opens the lens. With a fixed gate
                // the search rejected the side view and the rump hid
                // the foot precisely when it began to push.
                const double Gate=FMath::Tan(FMath::DegreesToRadians(StreetLens::OrbitFOV(Local,R)*.5));
                const double Clip=FMath::Max(0.,FMath::Abs(Local.Y)+R*1.85-.89*Gate*Local.X)+
                    FMath::Max(0.,FMath::Abs(Local.Z)+R*1.65-.53*Gate*Local.X);
                // The pole can be clear while the back hides the
                // hands. Prefer a clear sightline along the wall.
                const V Out=Dir(Strand.ClimbNormal);
                const double FaceOn=FMath::Max(.0,(Dir(Clear-Root)|Out)-.78);
                double Hidden=FaceOn*Strand.Grip*R*33.;
                // Rank the view of the actual support, including
                // distance to the centre of the mantle. A line to
                // the foot through the torso is still obstructed.
                if(Player.UsesPads()&&Strand.Grip>0.) for(int Leg=2;Leg<4;++Leg) {
                    const auto& Heel=Strand.Paws[Leg];
                    if(!Heel.Seated||!Heel.Base.IsValid()) continue;
                    const double Gap=FMath::PointDistToSegment(Root,Clear,Heel.Point);
                    Hidden+=FMath::Max(.0,1.19*R-Gap)*FMath::Min(1.,Heel.Strain)*6.5*Strand.Grip;
                }
                // On an outside corner a pair of footholds can look like
                // one, or disappear behind the abdomen. Reward camera
                // positions showing two distinct loaded contacts. Score
                // in the plane of the lens so looking around stays free.
                if(BearingView) {
                    const V Axis=Framing.Vector();
                    double Sight[6]={},BestPair=0.,Front=0.;
                    for(int i=0;i<6;++i) {
                        const auto& Paw=Strand.Paws[i];
                        if(!Paw.Seated||!Paw.Base.IsValid()) continue;
                        const V ToEye=(Clear-Paw.Point).GetSafeNormal();
                        const double Side=FMath::SmoothStep(.02,.4,ToEye|Paw.Normal);
                        const double Room=FMath::PointDistToSegment(Root,Clear,Paw.Point);
                        // A fully hidden hand must still give the lens
                        // a direction to move before it clears the back.
                        const double Gap=FMath::Min(1.,Room/(1.33*R));
                        Sight[i]=Side*Gap*FMath::SmoothStep(.02,.22,Paw.Reaction.Size());
                        if(i<2&&Player.UsesPads()) {
                            // Even when the toe peeks around the silhouette,
                            // the shoulder may hide the entire forearm.
                            // Score the loaded elbow against the trunk.
                            const double ArmGap=FMath::PointDistToSegment(Root,Clear,Paw.Hinge);
                            const double Exposed=FMath::SmoothStep(.38*R,1.21*R,ArmGap);
                            Hidden+=Strand.Grip*R*17.*FMath::SmoothStep(.04,.31,Paw.Reaction.Size())*(1.-Exposed);
                        }
                        if(i<2) Front=FMath::Max(Front,Sight[i]);
                        for(int j=0;j<i;++j) if(Sight[j]>0.) {
                            const V Span=V::VectorPlaneProject(Paw.Point-Strand.Paws[j].Point,Axis);
                            const double Apart=FMath::SmoothStep(.38,.95,Span.Size()/R);
                            // Pads 0/1 reach, 2/3 drive, 4/5 brace.
                            // Show the transfer across the trunk even
                            // if both rear heels would be easier to see.
                            const double Transfer=j<2&&i>=2?(i<4?1.:.8):.48;
                            BestPair=FMath::Max(BestPair,Sight[i]*Sight[j]*Apart*Transfer);
                        }
                    }
                    Hidden+=Strand.Grip*R*(16.*(1.-Front)+11.*(1.-BestPair));
                }
                // When a wire passes across the view, preserve the
                // shoulder we chose on approach. Changing sides now
                // hides a full stroke behind the body.
                const double Swap=FMath::Max(.0,Local.Y*FMath::Sign(Across))*WallView;
                return Hidden+4.*Swap+14.*Loss(Clear,V::ZeroVector)+7.*Loss(Clear,Travel)+
                    (.36+.75*WallView)*V::Dist(Ideal,At)+
                    2.7*V::Dist(At,Clear)+.78*V::Dist(Camera,Clear)+12.*Clip;
            };
            double MinCost=Rank(Ideal);
            for(double Side:{-4.8,-3.6,-2.4,-1.2,.0,1.2,2.4,3.6,4.8}) for(double Rise:{-.92,.0,.92,1.84}) {
                const V At=Ideal+R*(Right*Side+Up*(Rise*(1.+Strand.Grip)));
                const double CostHere=Rank(At);
                if(CostHere<MinCost) {MinCost=CostHere;Desired=At;}
            }
            if(ShiftToBank>0.) {
                // A vertical rise alone threads the space between the
                // two wires. Slide on the near side of the span and
                // test a shorter boom before giving up the sightline.
                const V AcrossSpan=Ideal+Bank*ShiftToBank;
                const V Vertical=Framing.RotateVector(Up);
                const V Forward=Framing.Vector();
                double Best=DBL_MAX;
                auto Consider=[&](V At) {
                    const V Clear=Sweep(At);
                    if(((Clear-AcrossSpan)|Bank)<-1.) return;
                    const V Local=Framing.UnrotateVector(Root-Clear);
                    if(Local.X<2.6*R) return;
                    const double Gate=FMath::Tan(FMath::DegreesToRadians(StreetLens::OrbitFOV(Local,R)*.5));
                    const double Clip=FMath::Max(.0,FMath::Abs(Local.Y)+R*1.85-.89*Gate*Local.X)+
                        FMath::Max(.0,FMath::Abs(Local.Z)+R*1.65-.53*Gate*Local.X);
                    const double Miss=FMath::Max(.0,FMath::Abs(Local.Y)+.93*R-.68*Local.X)+
                        FMath::Max(.0,FMath::Abs(Local.Z)+.66*R-.396*Local.X);
                    const double Score=V::Dist(Clear,Ideal)+.45*V::Dist(Clear,Camera)+24.*Miss+15.*Clip+
                        12.*Loss(Clear,V::ZeroVector);
                    if(Score<Best) {Best=Score;Desired=Clear;}
                };
                Consider(AcrossSpan);
                Consider(AcrossSpan-Up*((Vertical|Bank)*ShiftToBank/FMath::Max(.24,Vertical.Z)));
                const double SideGain=Right|Bank;
                const double Depth=(Root-Ideal)|Forward;
                if(FMath::Abs(SideGain)>.15) for(double Scale:{1.1,1.,.9,.8,.7,.6}) {
                    const V Mid=Root-Forward*(Depth*Scale)+Vertical*(R*.21);
                    Consider(Mid+Right*(((AcrossSpan-Mid)|Bank)/SideGain));
                }
            }
            // Only slew the clearance correction. Mouse motion remains
            // immediate even if the nearest free path changes sides.
            // A collision can stop the body partway through the frame.
            // Carry the eye by solved travel, not the outgoing velocity.
            const V PreviousOffset=Camera+Motion-Ideal;
            const V Extra=Desired-Ideal;
            const double Turn=FMath::DegreesToRadians(FMath::Abs(FMath::FindDeltaAngleDegrees(Lens.Yaw,View.Yaw)));
            const V Limit=PreviousOffset-Extra;
            const double Shift=FMath::Max(1350.*Dt,Back*Turn);
            Desired+=Limit+(-Limit).GetClampedToMaxSize(Shift);
        }
    }
    // Ease the boom along the wall before its end would enter the
    // mantle. A correction to eye position never rotates the sights.
    const V Arm=Desired-Pivot;
    // A turn near a trunk must find room for the landing as well
    // as the core. Search on the full framing radius before accepting
    // an eye between the shoulder blades.
    const double Radius=FMath::Max((Targeting()?StreetLens::LockRange:2.12)*R,62.);
    const double Turn=FMath::DegreesToRadians(FMath::Abs(FMath::FindDeltaAngleDegrees(Lens.Yaw,View.Yaw)));
    const double Swing=Dt>0.?FMath::SmoothStep(1.7,4.0,Turn/Dt):0.;
    auto Outside=[&](V At) {
        const V Projected=Framing.UnrotateVector(Root-At);
        return FMath::Max(0.,FMath::Abs(Projected.Y)+R*.73-Projected.X*.68)+
            FMath::Max(0.,FMath::Abs(Projected.Z)+R*(.54+.38*Swing)-Projected.X*.396);
    };
    FHitResult Screen;
    World->SweepSingleByChannel(Screen,Pivot,Desired,FQuat::Identity,ECC_Camera,Probe,Query);
    V Free=Screen.bBlockingHit?Screen.Location:Desired;
    if(Screen.bBlockingHit&&Targeting()&&!Held)
        if(const auto Open=StreetLens::ClearRim(*World,Pivot,Desired,R,Screen,Query)) Free=*Open;
    // A tall passing vehicle can cut the orbit in two. Keeping the
    // feet in shot then drives the lens farther across the road until
    // even the upper shoulder ray hits the bonnet. Start coming in
    // along the clear edge while the centre is still in view.
    // A lock already has a turn and a sightline to the other body.
    // Pulling back toward a passing bonnet fights that turn.
    const bool Passing=!Targeting()&&Screen.bBlockingHit&&Coachwork.Contains(Screen.GetComponent())&&
        Screen.GetComponent()->Bounds.GetBox().Max.Z>Pivot.Z+R*.8&&
        // A vehicle behind a clear carrying eye can stop the boom
        // extending without covering the grip. Yield to it when the
        // moving face will reach the lens, including the usual stand-off.
        (!Held||!Screen.IsValidBlockingHit()||
         ((Camera+Motion-Screen.Location-Screen.GetComponent()->GetPhysicsLinearVelocity()*Dt)|Screen.Normal)<=.25);
    // The carrying eye can reach the rack at full extension and then
    // slide vertically along it. Retain the same stand-off as SlideEye
    // before the full eye and shoulder sweeps, even on a long frame.
    if(Held&&!Targeting()&&!Passing&&WallView<=0.&&Screen.IsValidBlockingHit())
        Free+=(Pivot-Free).GetClampedToMaxSize(.25);
    const V NearFace=Free;
    if(V::Dist(Free,Pivot)<Radius||Outside(Free)>0.) {
        auto Score=[&](V At) {
            return V::Dist(At,Desired)+.63*V::Dist(At,Camera)+4.*Outside(At)+
                12.*FMath::Max(0.,Radius-V::Dist(At,Pivot));
        };
        double Best=Score(Free);
        auto Test=[&](V At) {
            const V Clear=Sweep(At);
            const double Error=Score(Clear);
            if(Error<Best) {Best=Error;Free=Clear;}
        };
        Test(Camera);
        Test(Pivot-Framing.Vector()*Back);
        const V Behind=-Framing.Vector()*Radius;
        for(double Angle:{0.,-16.,16.,-31.,31.}) Test(Pivot+Behind.RotateAngleAxis(Angle,Up));
        Test(Desired-Right*(2.08*R));
        const Rot Bearing=Arm.Rotation();
        for(double Angle:{0.,-32.,32.,-61.,61.,-88.,88.}) {
            for(double Elevation:{Bearing.Pitch,43.,68.})
                Test(Pivot+Rot(Elevation,Bearing.Yaw+Angle,0).Vector()*(Radius*1.23));
        }
    }
    // A turn towards a locked rival is predictable. Retract before the
    // eye meets a corner, leaving enough room to orbit on the near side.
    double TurnAhead=0.;
    bool CityCorner=false;
    double CornerRoom=DBL_MAX;
    if(Targeting()) {
        // Predict the turn accepted by the shoulder sweep. Direct
        // aim can point into a wall that the lens already rejected.
        const double Remaining=FMath::FindDeltaAngleDegrees(Framing.Yaw,FreeLock?RenderAim.Yaw:LockBearing);
        if(FMath::Abs(Remaining)>1.) {
            for(double Ahead:{.05,.10,.15}) {
                const double Delta=FMath::Clamp(Remaining,-280.*Ahead,280.*Ahead);
                TurnAhead=Delta;
                const V Next=Pivot+Arm.RotateAngleAxis(Delta,Up);
                const double Room=V::Dist(Pivot,Sweep(Next))+Ahead*780.;
                Free=Pivot+(Free-Pivot).GetClampedToMaxSize(FMath::Max(Radius,Room));
                if(Delta==Remaining) break;
            }
        }
    }
    // At city scale the previous eye can be travelling down a
    // different lane from the target. Find how much of each boom
    // survives the turn, including the body's advance. Start braking
    // on this side of a roof instead of trying to climb through it.
    if(City>0.&&!Targeting()&&!CameraLoad()&&WallView<=0.&&!Passing&&Dt>0.&&Framing.Pitch<0.) {
        const double Rate=FMath::Clamp(FMath::FindDeltaAngleDegrees(Lens.Yaw,Framing.Yaw)/Dt,-150.,150.);
        const V Velocity=(Motion/Dt).GetClampedToMaxSize(4.*R);
        if(FMath::Abs(Rate)>5.||Velocity.SizeSquared()>FMath::Square(.12*R)) {
            const V Carried=Camera+Motion-Pivot;
            double Room=V::Distance(Free,Pivot);
            for(double Ahead:{.08,.16,.24,.32}) {
                const double Arc=Rate*Ahead;
                const V From=Pivot+Velocity*Ahead;
                for(const V& Span:{Arm,Carried}) {
                    FHitResult Block;
                    const V End=From+Span.RotateAngleAxis(Arc,Up);
                    if(!World->SweepSingleByChannel(Block,From,End,FQuat::Identity,ECC_Camera,Probe,Query)||
                       Block.bStartPenetrating||Block.Distance<.9*R) continue;
                    const double Brake=Block.Distance+Ahead*R*4.8;
                    if(Brake>=Room) continue;
                    Room=Brake;
                    CityCorner=true;
                    TurnAhead=Arc;
                }
            }
            if(CityCorner) {
                CornerRoom=FMath::Max(1.48*R,Room);
                Free=Pivot+(Free-Pivot).GetClampedToMaxSize(CornerRoom);
            }
        }
    }
    const double Gap=V::Distance(Free,Pivot);
    const double Ratio=FMath::Min(1.,Gap/Arm.Size());
    const bool Restricted=Ratio<.996||ArmFraction<.99;
    ArmFraction=FMath::Min(Ratio,FMath::FInterpTo(ArmFraction,Ratio,Dt,7.));
    V Goal=Pivot+(Free-Pivot).GetSafeNormal()*FMath::Min(Gap,FMath::Max(Radius,ArmFraction*Arm.Size()));
    if(Restricted) {
        // At lock acquisition the clear boom already travels an arc each
        // frame. Allow this much lateral travel on a blocked turn too.
        const double Arc=V::Dist2D(Camera,Pivot)*FMath::Min(.32,Turn);
        const double Limit=FMath::Max(1750.*Dt,Arc)+Motion.Size();
        const V Step=Camera+(Goal-Camera).GetClampedToMaxSize(Limit);
        // A post can cut the direct chord back to the shoulder. Keep
        // the eye on this side and walk around it in bounded steps.
        double Best=DBL_MAX;
        auto Approach=[&](V At) {
            const V Clear=Sweep(At);
            const double GapToBody=V::Distance(Clear,Pivot);
            if(GapToBody<1.46*R) return;
            const double Overshoot=FMath::Max(0.,V::Dist(Clear,Camera)-Limit);
            const double Distance=V::Dist(Clear,Goal)+7.*Overshoot+(8.+9.*Swing)*Outside(Clear)
                +9.*Swing*FMath::Max(0.,Radius-GapToBody);
            if(Distance<Best) {Best=Distance;Free=Clear;}
        };
        Approach(Step);
        if(Best==DBL_MAX||V::Dist(Free,Camera)>Limit+1.) {
            const V Current=Camera-Pivot;
            const double Shrink=FMath::Min(Current.Size(),Limit);
            Approach(Camera-Current.GetSafeNormal()*Shrink);
            for(double Sign:{-1.,1.}) {
                const V Tangent=Dir(Up^Current);
                Approach(Camera+Tangent*(Sign*Limit*.78)-Current.GetSafeNormal()*(.56*Shrink));
            }
        }
        // A fast turn can leave the old boom on the wrong side of
        // the cursor. Recover the sightline while keeping wall clearance.
        if(Best==DBL_MAX||Outside(Free)>0.||V::Dist(Free,Pivot)<Radius) {
            Approach(Goal);
            Approach(Pivot-Framing.Vector()*FMath::Max(Radius,ArmFraction*Back));
        }
        if(Best!=DBL_MAX) Goal=Free;
    }
    // When the arm is short the entire leg can fall outside the
    // bottom ray even with the core still visible. Recover the space
    // below it in the lens plane, keeping the player's aim unchanged.
    const V Framed=Framing.UnrotateVector(Root-Goal);
    const double Margin=FMath::Max(0.,Framed.X*.398-1.66*R);
    const double Lift=R*.145*(1.-FMath::SmoothStep(2.6,3.8,Framed.X/R));
    if(FMath::Abs(Framed.Z-Lift)>Margin) {
        const double Adjust=Framed.Z-Lift-FMath::Clamp(Framed.Z-Lift,-Margin,Margin);
        const V FramingStep=Framing.RotateVector(Up*Adjust);
        const V Lower=Sweep(Goal+FramingStep);
        if(V::Dist(Lower,Goal)<FMath::Abs(Adjust)+1.&&V::Dist(Lower,Pivot)>=1.46*R) Goal=Lower;
        else {
            // Moving down the lens plane enters the glass on an
            // oblique shot. Slide vertically, keeping wall clearance.
            const V Along=Goal+Up*(Adjust/FMath::Max(.24,Framing.RotateVector(Up).Z));
            const V Clear=Sweep(Along);
            if(V::Dist(Clear,Along)<1.&&V::Dist(Clear,Pivot)>=1.46*R) Goal=Clear;
            else if(Adjust<0.&&!Targeting()) {
                // Both boom sweeps can meet the paving just short of
                // full leg room. Keep the clear part of the drop only
                // when the same plane continues beneath the lens.
                FHitResult Paving;
                if(World->SweepSingleByChannel(Paving,Goal,Goal+FramingStep,FQuat::Identity,ECC_Camera,Probe,Query)&&
                   Paving.IsValidBlockingHit()&&Paving.Normal.Z>.5&&(Paving.Normal|Paving.ImpactNormal)>.999&&
                   FMath::Abs((Lower-Paving.Location)|Paving.Normal)<.01&&FMath::Abs((Clear-Paving.Location)|Paving.Normal)<.01) {
                    const V Partial=Paving.Location+(Goal-Paving.Location).GetClampedToMaxSize(.25);
                    if(V::Dist(Partial,Pivot)>=1.46*R&&Sweep(Partial).Equals(Partial,.01)&&
                       !World->SweepTestByChannel(Camera,Partial,FQuat::Identity,ECC_Camera,Probe,Query)) Goal=Partial;
                }
            }
        }
    }
    bool FreePunch=false;
    TOptional<V> PunchReturn;
    // At arm's length the side boom can turn an overhead blow across
    // the chest. Roll that offset over the crest as the hand rises.
    // Keep the full leg margin and stay on the same visible face.
    if(!Targeting()&&!Held&&WallView<=0.&&City<1.&&View.Pitch>0.&&Player.ShoulderOpen()>0.&&!CameraLoad()) {
        const V Ray=View.Vector();
        const double Reach=Player.ReachScale(1.)*R;
        auto OnFace=[&](V Eye) {
            const V Start=Eye+Ray*FMath::Max(0.,((Root-Eye)|Ray)+.4*R);
            return Trace(Start,Start+Ray*Reach,0.,Player.Body);
        };
        const auto Face=OnFace(Goal);
        // A wide fist can meet a receiver while the sight ray is
        // still clear. Keep the same shoulder through the stroke
        // until the player turns past the hand.
        const bool Finishing=Player.Swing>0.f&&(Player.Strike|Ray)>0.&&
            V::VectorPlaneProject(Player.Strike,Ray).Size()*Reach<=Player.StrikePad(Player.Power)*R;
        // A checked fist is closer than full extension. Follow only
        // while the player still looks through the actual pad.
        if(Player.Connected&&Player.FaceResistance>0.f&&Player.Charge<=0.f&&
           Player.Flexor.Active&&Player.Flexor.Palm<=0.) {
            const V End=Player.Flexor.At(1.);
            if(((End-Root)|Ray)>R&&V::VectorPlaneProject(End-Root,Ray).Size()<=Player.StrikePad(Player.Power)*R)
                PunchReturn=End;
        }
        FreePunch=!Face.bBlockingHit&&!Player.Trapped&&Framing.Equals(View,.0001)&&
            (Player.Strike.Equals(Ray,.0001)||Finishing||PunchReturn.IsSet());
        if(Face.IsValidBlockingHit()&&Face.GetComponent()&&!Face.GetComponent()->IsSimulatingPhysics()&&
           V::DistSquared(Root,Face.ImpactPoint)<=Reach*Reach) {
            const V Boom=Framing.UnrotateVector(Goal-Root);
            const double Roll=(1.-City)*Player.ShoulderOpen()*FMath::SmoothStep(.0,Player.StrikePad(1.)*R/Reach,Ray.Z);
            // A narrow post can block the last few degrees of the
            // arc. Retain the clear portion beside its actual edge.
            auto ClearRoll=[&](double Amount,double Extra=0.) {
                const double Offset=Boom.Y*(1.-Amount);
                const double Height=FMath::Max(Boom.Z,FMath::Sqrt(FMath::Max(0.,FMath::Square(1.04*R)-Offset*Offset)))+Extra;
                const double Depth=FMath::Max(-Boom.X,(Height+1.66*R)/.398);
                const V Over=Root+Framing.RotateVector(V(-Depth,Offset,Height));
                const auto Upper=OnFace(Over);
                if(!Upper.IsValidBlockingHit()||Upper.GetComponent()!=Face.GetComponent()||Upper.Item!=Face.Item||
                   (Upper.ImpactNormal|Face.ImpactNormal)<.99||V::DistSquared(Root,Upper.ImpactPoint)>Reach*Reach||
                   !Sweep(Over).Equals(Over,.01)) return false;
                Goal=Over;
                return true;
            };
            // Skimming a horizontal bar can cost most of the turn.
            // Try one more core clearance above it on the same face
            // before conceding any sideways offset to a real post.
            if(!ClearRoll(Roll)&&!ClearRoll(Roll,.04*R*Roll)) {
                double Low=0.,High=Roll;
                for(int Step=0;Step<5;++Step) {
                    const double Test=(Low+High)*.5;
                    if(ClearRoll(Test)) Low=Test;
                    else High=Test;
                }
            }
        }
    }
    // Start with the prey already under the player's strike. Carry
    // the same subject through contact and the opening of the mouth.
    // A real grip always wins, and a missed reach cannot own the eye.
    auto HuntSubject=[&]() -> UPrimitiveComponent* {
        if(Player.Feeding&&!Player.Ingest.IsZero()) return Player.Grip.Get();
        if(Player.Stun>0.f) return nullptr;
        auto* Marked=HuntTarget.Get();
        const auto* Kind=Parts.Find(Marked);
        if(!Marked||!Kind) return nullptr;
        const bool Live=Kind->Kind==FPart::Bird||Kind->Kind==FPart::Prey;
        if(Live) {
            if(Player.Charge<=0.f&&(Player.Swing<=0.f||Player.Connected)) return nullptr;
        } else if(Kind->Kind!=FPart::Meat||
            !(Player.Connected&&(Player.Swing>0.f||Player.Cool>0.f||(Player.Feeding&&Player.Feed<1.f)))||
            V::Dist(Root,Marked->GetComponentLocation())>=Player.FeedReach()) return nullptr;
        return Trace(Root,Marked->GetComponentLocation(),0.,Player.Body).GetComponent()==Marked?Marked:nullptr;
    };
    if(Tune.HuntFrame>0.f&&!Targeting()&&!CameraLoad()&&WallView<=0.&&!Player.Trapped&&
       Player.Squeeze<=0.f) if(auto* Meal=HuntSubject()) {
        const V Bite=Meal->GetComponentLocation();
        const double Ahead=Framing.Vector()|(Bite-Root).GetSafeNormal();
        const V BodyAt=Framing.UnrotateVector(Root-Goal);
        const double Room=.733*BodyAt.X-1.55*R;
        const double Hidden=StreetLens::CastGap(Goal,Root,Pivot,Bite).Size();
        const double Edge=FMath::Max(1.,Meal->Bounds.BoxExtent.GetMin());
        const double Reach=Tune.HuntFrame*FMath::SmoothStep(.37,.84,Ahead)*(1.-FMath::SmoothStep(R,R+Edge,Hidden));
        if(Reach>0.&&Room>FMath::Abs(BodyAt.Y)) {
            // Look around the full shoulder before the strike. SightAim
            // converges from the eye, so test the actual next step with
            // the same prey selector before accepting the wider stance.
            const bool Winding=Player.Charge>0.f;
            const double Rise=Winding?FMath::Clamp(.398*BodyAt.X+BodyAt.Z-1.66*R,.0,R):.0;
            auto HuntLane=[&](double Width,double Height) {
                V At=Goal+(Right*(BodyAt.Y+(BodyAt.Y>0.?-Width:Width))+Framing.RotateVector(Up)*Height)*Reach;
                if(Winding) {
                    const V PriorAim=Root+Framing.RotateVector(Lens.UnrotateVector(Camera+Motion-Root));
                    At=PriorAim+(At-PriorAim).GetClampedToMaxSize(StreetLens::OrbitStep(R,Dt));
                    TGuardValue<V> PreviewEye(Camera,At);
                    TGuardValue<Rot> PreviewLens(Lens,Framing);
                    UPrimitiveComponent* Seen=nullptr;
                    WindupDirection(Player,&Seen);
                    if(Seen!=Meal) return false;
                }
                const V Mark=Framing.UnrotateVector(Bite-At);
                const double HuntGap=StreetLens::CastGap(At,Root,Pivot,Bite).Size();
                if(FMath::Abs(Mark.Y)>=.733*Mark.X||FMath::Abs(Mark.Z)>=.398*Mark.X||
                   HuntGap<=Hidden||(Height<0.&&HuntGap<R)||!Sweep(At).Equals(At,.01)||
                   World->SweepTestByChannel(Camera,At,FQuat::Identity,ECC_Camera,Probe,Query)||
                   Trace(At,Bite,0.,Player.Body).GetComponent()!=Meal) return false;
                Goal=At;
                return true;
            };
            // When the mouth and cut are both low, bring the higher
            // one to the aim plane only if the meal clears the body.
            const double Low=FMath::Min(.0,FMath::Max(BodyAt.Z,Framing.UnrotateVector(Bite-Goal).Z));
            if(Winding) {
                // The next step towards a wider angle can put a
                // different animal under the cursor. Keep the last
                // clear angle if it still selects the original prey.
                const double Width=FMath::Min(Room,2.*R);
                if(Room<=R||!HuntLane(Width,Rise)) {
                    const V Prior=Framing.UnrotateVector(Camera+Motion-Root);
                    const double HeldWidth=FMath::Abs(Prior.Y);
                    if(HeldWidth<=R||HeldWidth>=Width||Prior.Y*BodyAt.Y>=0.||
                        !HuntLane(HeldWidth,Rise))
                        HuntLane(FMath::Min(Room,R),Rise);
                }
            } else if(Low==0.||!HuntLane(Room,Low)) HuntLane(Room,.0);
        }
    }
    // A clear ray to the player can still put a held or recently
    // released load behind its own shoulder. Slide on the same side
    // of the lens before the skin framing and swept slew checks.
    // Both sides of the throw use the same stride margin. Bracket
    // the transition so the caller can keep the required endpoint.
    auto LoadRoom=[&](double Depth){return .733*Depth-1.55*R;};
    auto Bracket=[](double Low,double High,int Steps,auto OnNearSide) {
        for(int Step=0;Step<Steps;++Step) {
            const double Mid=(Low+High)*.5;
            if(OnNearSide(Mid)) Low=Mid;
            else High=Mid;
        }
        return TPair<double,double>(Low,High);
    };
    const FContact* CastTouch=nullptr;
    TOptional<V> CastBearing;
    bool ScreenedHit=false;
    bool PassShoulder=false;
    UPrimitiveComponent* Departing=nullptr;
    UPrimitiveComponent* Recoiling=nullptr;
    auto RimAt=[&](UPrimitiveComponent* Piece,V From,TOptional<V>* Bottom=nullptr) {
        TArray<V,TInlineAllocator<4>> Lip;
        if(Piece) if(const auto* Cage=Piece->GetBodySetup()) {
            const auto& Pose=Piece->GetComponentTransform();
            double Bound[4]={DBL_MAX,DBL_MAX,DBL_MAX,DBL_MAX};
            V Outer[4]{};
            auto ProjectLip=[&](V Point) {
                const V D=Framing.UnrotateVector(Point-From);
                if(D.X<=1.) return;
                const double Edge[4]={D.Y/D.X,-D.Y/D.X,D.Z/D.X,-D.Z/D.X};
                for(int j=0;j<4;++j) if(Edge[j]<Bound[j]) {Bound[j]=Edge[j];Outer[j]=Point;}
            };
            for(const auto& Box:Cage->AggGeom.BoxElems) {
                const FTransform Local=Box.GetTransform();
                for(int k=0;k<8;++k) {
                    const V Corner(k&1?Box.X:-Box.X,k&2?Box.Y:-Box.Y,k&4?Box.Z:-Box.Z);
                    ProjectLip(Pose.TransformPosition(Local.TransformPosition(Corner*.5)));
                }
            }
            for(const auto& Hull:Cage->AggGeom.ConvexElems) {
                const auto& Local=Hull.GetTransform();
                for(const V& Corner:Hull.VertexData) ProjectLip(Pose.TransformPosition(Local.TransformPosition(Corner)));
            }
            if(Bound[0]!=DBL_MAX) {
                if(Bottom) *Bottom=Outer[2];
                else for(const V& Corner:Outer) Lip.AddUnique(Corner);
            }
        }
        return Lip;
    };
    if(!Targeting()&&WallView<=0.) if(auto* Parcel=CameraLoad()) {
        const bool InHand=Parcel==Held;
        const V Centre=Parcel->Bounds.Origin;
        const V Along=Framing.UnrotateVector(Centre-Root);
        if(Along.X>FMath::Abs(Along.Y)) {
            const V Subject=Framing.UnrotateVector(Root-Goal);
            const double CastRoom=LoadRoom(Subject.X)-FMath::Abs(Subject.Y);
            // HandleDebris has latched the aim before the wind-up.
            // Start the same swept pan while the hand is still closed.
            const bool Driving=InHand&&ThrowTime>0.f;
            const V Palm=InHand?Parcel->GetComponentTransform().TransformPosition(GripPatch):Centre;
            const bool LoadedPalm=InHand&&GripAge>=PalmCloseSeconds&&((Palm-Root)|Framing.Vector())>R;
            // After release of the key the case swings out over the
            // elbow. A short boom can follow it back across the line
            // of the throw while the hand is still closed.
            if(Driving&&Restricted&&(ThrowAim|Framing.Vector())>0.) {
                const V From=Parcel->GetComponentLocation();
                const auto Stop=Trace(From,From+ThrowAim*12000.,0.,Player.Body,Parcel);
                if(Stop.IsValidBlockingHit()) CastBearing=Stop.ImpactPoint;
            }
            const double Room=InHand&&!Driving?FMath::Min(1.8*R,CastRoom):CastRoom;
            // Once aim is committed, leave room for the visible
            // width of the throw at the shoulder plane. A centre
            // tangent alone hides the lower edge behind the back.
            const double WidthAtShoulder=(Parcel->Bounds.BoxExtent|Right.GetAbs())*
                Subject.X/FMath::Max(1.,Subject.X+Along.X);
            const bool Flying=!InHand&&LaunchedDebris.Get()==Parcel;
            // Once the player commits to the throw, the wrist and
            // the load need the same clear path through the frame.
            // Start the sightline search while the hand is closed.
            if(Driving||Flying) Departing=Parcel;
            if(Flying&&ClearedLaunch(Parcel)) {
                const double Kg=FMath::Max(.08f,Parcel->GetMass());
                const auto* ThrownPart=Parts.Find(Parcel);
                const bool Canvas=ThrownPart&&ThrownPart->Kind==FPart::Loose&&ThrownPart->FabricCanopy();
                const bool Case=Displays.Contains(Parcel);
                // Present sees the same queue that ProcessContacts will spend.
                // A later blow on the opposite edge cannot move that first stop.
                for(const auto& Receipt:Contacts) {
                    if(Receipt.Object!=Parcel||!Receipt.Hit.bBlockingHit||Receipt.Hit.GetComponent()==Player.Body) continue;
                    if(Receipt.CrushJ>0.) continue;
                    // A brush with loose stock leaves the parcel in flight.
                    // Aim at an arrest only when the impact can spend the
                    // throw or break the case. The solver still owns the hit.
                    const auto* TargetBody=Receipt.Hit.GetComponent();
                    const double Change=Receipt.Impulse.Size()/Kg;
                    const double Work=Canvas||TargetBody==Rival.Body||TargetBody==Scout.Body?
                        Receipt.ClosingWork():.00005*Kg*Change*Change;
                    if(!FContact::StopsThrow(Change,Work)&&!(Case&&Receipt.ClosingWork()>=Tune.CaseCrush)) continue;
                    CastTouch=&Receipt;
                    break;
                }
            }
            const bool Casting=Driving||Flying;
            const double Border=(!InHand||Driving)?FMath::Clamp(WidthAtShoulder,.0,(Casting?1.18:.53)*R):0.;
            const double Rise=FMath::Clamp(.398*Subject.X+Subject.Z-1.55*R,.0,Border*1.6);
            const V Vertical=Framing.RotateVector(Up);
            V Shift=Right*Room+Vertical*Rise;
            // A low throw crosses below the shoulder. An upward crane
            // then moves the lower corner behind the back. Compare the
            // two tangents at the same distance before backing away.
            const double After=InHand?0.:ReleaseView.Rebound(Time);
            if(After>0.&&!Departing) Recoiling=Parcel;
            if(After>0.&&Border>0.) {
                const V Tip=ReleaseView.Contact;
                const double Drop=FMath::Clamp(.398*Subject.X-Subject.Z-1.55*R,.0,Border*1.6);
                const V Low=Right*Room-Vertical*Drop;
                if(Drop>0.&&((Tip-Pivot)|Up)<0.&&FMath::PointDistToSegment(Pivot,Goal+Shift,Tip)<R*.82&&
                    FMath::PointDistToSegment(Pivot,Goal+Low,Tip)>FMath::PointDistToSegment(Pivot,Goal+Shift,Tip)) {
                    // Find the local floor under the eye. A boom sweep
                    // ending at the ground also loses depth, so projecting
                    // that shortened arm onto the vertical overshoots it.
                    FHitResult Floor;
                    const V Top=Goal+Right*Room;
                    World->SweepSingleByChannel(Floor,Top,Goal+Low,FQuat::Identity,ECC_Camera,Probe,Query);
                    const double FreeDrop=Floor.bBlockingHit?FMath::Max(0.,double(Floor.Distance)-.5):Drop;
                    const V Lower=Right*Room-Vertical*FreeDrop;
                    if(Sweep(Goal+Lower).Equals(Goal+Lower,.01)) Shift=Lower;
                }
            }
            // When the mouse turns across a flying load a clear tangent
            // can be on the other side of the player's back. Stay on
            // the visible side while the framing gate still reaches it.
            const V CastSide=Up^(Centre-Pivot);
            const bool KeepSide=(!InHand||Driving)&&((Camera+Motion-Pivot)|CastSide)>0.&&
                ((Goal+Shift-Pivot)|CastSide)>0.;
            // A centre tangent can clear the top of a tall case while
            // the returning hand crosses its lower rim. Use the actual
            // silhouette to choose the destination before limiting travel.
            // Once the shoulder covers an actual hit, let the contact
            // tangent in ResolveStep lead. The silhouette is still
            // scored there, alongside the point receiving the impulse.
            ScreenedHit=CastTouch&&
                StreetLens::CastGap(Camera+Motion,Root,Pivot,CastTouch->Hit.ImpactPoint).Size()<.82*R;
            // Once the load falls across the body the impact can stay
            // clear above the shoulder while the bottom rim is hidden.
            // Test the live hull on the return side of that crossing.
            const bool Returning=!InHand&&!Flying&&ReleaseView.HitAt>=ReleaseView.At&&
                ((Camera+Motion-Pivot)|CastSide)<0.&&((Goal-Pivot)|CastSide)<0.;
            const auto Edges=RimAt((Returning||(Casting&&KeepSide&&!ScreenedHit))?Parcel:nullptr,Goal);
            // At the edge of the safe gate, trade depth for the
            // extra lateral room needed to see the struck corner.
            // Go only as far as the tangent, within one stride.
            double Bank=1.;
            auto EyeAt=[&](double Slide) {
                const V Wing=Right*(Bank*.733)+Vertical*((Shift|Vertical)<0.?0.:.398)-Framing.Vector();
                return Goal+Shift*FMath::Min(1.,Slide)+Wing*(1.9*R*FMath::Max(0.,Slide-1.));
            };
            auto Loss=[&](double Slide) {
                const V At=EyeAt(Slide);
                if(KeepSide&&((At-Pivot)|CastSide)<0.) return DBL_MAX;
                double Body=StreetLens::CastLoss(At,Root,Pivot,Centre,R+(1.-After)*Border/.82);
                // The load can extend beyond the shoulder while the
                // actual supporting hand is hidden behind the back.
                if(LoadedPalm) Body=FMath::Max(Body,StreetLens::CastLoss(At,Root,Pivot,Palm,R));
                for(const V& Corner:Edges) Body=FMath::Max(Body,StreetLens::CastLoss(At,Returning||(Flying&&!CastTouch)?Root:Pivot,Pivot,Corner,R));
                // Aim for the tangent itself. The last centimetre can
                // be shorter than even half a lateral camera step.
                if(CastBearing.IsSet()) Body=FMath::Max(Body,StreetLens::CastLoss(At,Root,Pivot,*CastBearing,R));
                // After a corner strike the centre can roll clear while
                // the damaged surface is still hidden by the shoulder.
                if(After<=0.) return Body;
                return FMath::Max(Body,After*StreetLens::CastLoss(At,Pivot,Pivot,ReleaseView.Contact,R));
            };
            auto Open=[&](V At) {
                return Sweep(At).Equals(At,.01)&&!Trace(At,Centre,0.,Player.Body,Parcel).bBlockingHit;
            };
            const double Current=Loss(0.);
            // The hand can close across the spine. If even the extended
            // boom hides it on this side, test the other shoulder. The
            // first few steps across the back may briefly lose clearance.
            const bool Carrying=LoadedPalm&&!Driving;
            const bool CrossGrip=Carrying&&Room>0.&&Current>0.&&
                (Along.Y<0.||((Palm-Root)|Right)<0.)&&Loss(1.)>0.&&Loss(2.)>0.;
            if((Returning||CrossGrip)&&Room>0.&&Current>0.) {
                // Both the eye and the ordinary boom now lie on the
                // other side. Avoid crossing the back to reach a worse
                // tangent. Keep the original sweep if a rack bars it.
                const double AcrossLoss=Loss(1.);
                const V Original=Shift;
                Shift-=Right*(CrossGrip?Room+LoadRoom(Subject.X)-Subject.Y:2.*Room);
                Bank=-1.;
                if(CrossGrip?(Loss(2.)>0.||!Open(EyeAt(1.))):
                    (Loss(1.)>=FMath::Min(Current,AcrossLoss)||!Open(EyeAt(1.)))) {
                    Shift=Original;
                    Bank=1.;
                }
            }
            if(Room>0.&&Current>0.&&Loss(1.)<Current) {
                // Stop at the near tangent. The search is purely
                // geometric. Only sweep the chosen position.
                const double Extra=Casting||Carrying?1.:After;
                const double ReachSlide=Extra>0.&&Loss(1.+Extra)<Loss(1.)?1.+Extra:1.;
                const double High=Bracket(0.,ReachSlide,6,[&](double Slide){return Loss(Slide)>0.;}).Value;
                const V Wider=EyeAt(High);
                if(Open(Wider)) {
                    Goal=Wider;
                    PassShoulder=CrossGrip&&Bank<0.;
                }
                else if(Driving||!InHand||GripAge>=PalmCloseSeconds) {
                    // The seized face can clear the shoulder before
                    // the whole case does. Use the same free part of
                    // the offset from grip closure through rebound.
                    const double Low=Bracket(0.,High,5,[&](double Slide){return Open(EyeAt(Slide));}).Key;
                    if(Low>0.&&Loss(Low)<Current) Goal=EyeAt(Low);
                }
            }
        }
    }
    // A broadside can leave a clear ray to the centre while the
    // rear shoulder passes through the eye. When the measured pose
    // projects past the available boom, take the free arc above it.
    // Aim stays on the commanded bearing throughout the rise.
    bool LiftingEye=false;
    V HighEye=V::ZeroVector;
    V HighFocus=Root;
    const bool LookingDown=View.Pitch<=0.&&WallView<=0.&&Dt>0.;
    // Both side booms can hit scenery while the centre ray is
    // clear through the carrier's back. Use the lowest open angle
    // above the shoulder that exposes both the hand and the plate.
    auto LookOver=[&](V Wrist,V Support,const FCollisionQueryParams& Sight,const FHitResult* Wall=nullptr) {
        const V Bias=Right*FMath::Clamp((Camera+Motion-Root)|Right,-1.04*R,1.04*R);
        for(double Fall=32.;Fall<=74.;Fall+=6.) {
            V Over=Pivot+Bias-Rot(-Fall,Framing.Yaw,0.).Vector()*Back;
            if(Wall) {
                // Keep the rise and the reach along the wall. The hit
                // location already includes clearance for the eye probe.
                const double Into=(Wall->Location-Over)|Wall->Normal;
                if(Into<=0.) continue;
                Over+=Wall->Normal*(Into+.5*Probe.GetSphereRadius());
                if(V::DistSquared(Over,Root)<Radius*Radius) continue;
            }
            if(FMath::PointDistToSegment(Pivot,Over,Wrist)<.96*R||
               FMath::PointDistToSegment(Pivot,Over,Support)<.96*R||
               !Sweep(Over).Equals(Over,.01)||
               World->LineTraceTestByChannel(Over,Wrist,ECC_Camera,Sight)||
               World->LineTraceTestByChannel(Over,Support,ECC_Camera,Sight)) continue;
            HighFocus=(Root+Wrist)*.5;
            HighEye=Over;
            LiftingEye=true;
            GuardSide=V::ZeroVector;
            break;
        }
    };
    if(LookingDown&&BoxedGuard) LookOver(GuardHand,Held->Bounds.Origin,Query);
    using StreetLens::CentreSlope;
    const double RimAngle=FMath::RadiansToDegrees(FMath::Atan(CentreSlope));
    double WristTrim=PriorTrim;
    bool HoldingWrist=Targeting()&&GripRecoil>0.f&&PriorTrim>0.&&WallView<=0.&&!Passing;
    bool ThreateningWrist=false;
    // With no load in hand the player's back can hide the next
    // windup. Only raise the lock for a real wrist in a striking
    // lane that reaches the player and is clear of scenery.
    if(LookingDown&&!Held&&GripRecoil<=0.f&&Targeting()&&!WatchingScout()&&!Counter.Turning()&&
       Rival.Body&&Rival.Flexor.Active) {
        const bool Folding=PriorTrim>0.&&!Passing&&Rival.Connected&&!Rival.DrivingStroke()&&Rival.Returning()>0.;
        const double Effort=Rival.Charge>0.f?Rival.Charge:Rival.Power;
        const V Wrist=Rival.Flexor.At(1.);
        const bool Approaching=(Rival.Charge>0.f||Rival.DrivingStroke())&&
            FMath::PointDistToSegment(Root,Rival.Pos(),Rival.StrokePoint(Effort,1.))<=R+Rival.Radius()*FCreature::PadScale(Effort);
        if((Folding||Approaching)&&((Wrist-Root)|Framing.Vector())>R) {
            FCollisionQueryParams Sight=Query;
            Sight.AddIgnoredComponent(Rival.Body);
            if(!World->LineTraceTestByChannel(Root,Wrist,ECC_Camera,Sight)) {
                ThreateningWrist=Approaching;
                if(Approaching&&FMath::PointDistToSegment(Pivot,Goal,Wrist)<.96*R) LookOver(Wrist,Rival.Pos(),Sight);
                // A cocked hand can clear the shoulder while the place
                // it will land is already hidden. Keep an open high eye
                // only if the charged pad would hit this player first.
                const V Above=Camera+Motion;
                V Lower=LiftingEye?HighEye:Goal;
                if(Approaching&&PriorTrim>0.&&(LiftingEye||(Rival.Charge>0.f&&Above.Z>Lower.Z))&&
                   FMath::PointDistToSegment(Pivot,Above,Wrist)>=.96*R) {
                    const double PadWidth=Rival.Radius()*FCreature::PadScale(Effort);
                    // The same exposed flank remains available when the
                    // fist starts moving. After contact, follow the actual
                    // seat only while the player is taking the blow.
                    TOptional<V> Bearing;
                    if(Rival.Charge<=0.f&&Rival.Connected) {
                        if(Rival.Receiver.Get()==Player.Body) Bearing=Rival.ContactPoint;
                    } else {
                        const auto Seat=Trace(Rival.StrokePoint(Effort,0.),Rival.StrokePoint(Effort,1.),PadWidth,Rival.Body);
                        if(Seat.GetComponent()==Player.Body&&!Seat.bStartPenetrating) Bearing=Seat.Location;
                    }
                    if(Bearing.IsSet()) {
                        const V Rim=*Bearing+Up*PadWidth;
                        // The narrow shoulder boom may only see the fist
                        // above a sign. Use the remaining width inside the
                        // stride gate if it also exposes the pad on arrival.
                        const double SideRoom=.733*Back-1.55*R;
                        if(LiftingEye&&SideRoom>1.04*R) {
                            const double NearSide=((Above-Root)|Right)<0.?-SideRoom:SideRoom;
                            auto Uncovered=[&](V At) {
                                const Rot Look((HighFocus-At).Rotation().Pitch,Framing.Yaw,0.);
                                if(!Sweep(At).Equals(At,.01)||
                                   World->SweepTestByChannel(Camera,At,FQuat::Identity,ECC_Camera,Probe,Query)) return false;
                                for(V Mark:{Root,Rival.Pos(),Wrist,Rim}) {
                                    const V Local=Look.UnrotateVector(Mark-At);
                                    if(FMath::Abs(Local.Y)>=.733*Local.X||FMath::Abs(Local.Z)>=.398*Local.X||
                                       World->LineTraceTestByChannel(At,Mark,ECC_Camera,Sight)||
                                       (Mark!=Root&&FMath::PointDistToSegment(Pivot,At,Mark)<.96*R)) return false;
                                }
                                return true;
                            };
                            for(double Fall=32.;Fall<=74.;Fall+=6.) {
                                const V Mid=Pivot-Rot(-Fall,Framing.Yaw,0.).Vector()*Back;
                                if(Mid.Z>HighEye.Z||(Mid.Z==HighEye.Z&&FMath::PointDistToSegment(Pivot,Lower,Rim)>=.96*R)) break;
                                const V Lane=Mid+Right*NearSide;
                                if(Uncovered(Lane)) {Lower=HighEye=Lane;break;}
                                const V FarLane=Mid-Right*NearSide;
                                if(Uncovered(FarLane)) {Lower=HighEye=FarLane;break;}
                            }
                        }
                        const double GuardRimGap=FMath::PointDistToSegment(Pivot,Lower,Rim);
                        if(Rival.Charge>0.f&&Above.Z>Lower.Z&&GuardRimGap<.96*R&&FMath::PointDistToSegment(Pivot,Above,Rim)>GuardRimGap&&Sweep(Above).Equals(Above,.01)&&
                           !World->LineTraceTestByChannel(Above,Wrist,ECC_Camera,Sight)&&
                           !World->LineTraceTestByChannel(Above,Rim,ECC_Camera,Sight)&&
                           !World->LineTraceTestByChannel(Above,Rival.Pos(),ECC_Camera,Sight)) {
                            LiftingEye=false;
                            HoldingWrist=true;
                        }
                    }
                }
                // A fist along the centre line disappears behind the
                // shoulder as the player steps. Open a sight line on
                // the striking side while the elbow is still loading.
                if(Approaching&&LiftingEye&&Rival.Charge>0.f&&!Passing) {
                    const double ArmSide=(Wrist-Rival.Pos())|Right;
                    const double Room=FMath::Min(2.12*R,.733*Back-1.55*R);
                    if(Room>1.04*R&&FMath::Abs(ArmSide)>.12*R) {
                        const V Lane=HighEye+Right*(FMath::Sign(ArmSide)*Room-((HighEye-Pivot)|Right));
                        auto Seat=[&](V At) {
                            return FMath::PointDistToSegment(Pivot,At,Wrist);
                        };
                        if(Seat(Lane)>Seat(HighEye)&&Sweep(Lane).Equals(Lane,.01)&&
                           !World->SweepTestByChannel(Camera,Lane,FQuat::Identity,ECC_Camera,Probe,Query)&&
                           !World->LineTraceTestByChannel(Lane,Rival.Pos(),ECC_Camera,Sight)&&
                           !World->LineTraceTestByChannel(Lane,Wrist,ECC_Camera,Sight)) HighEye=Lane;
                    }
                }
                // Pressure can end before either hand has returned. Keep
                // the open eye only if descending would mask a live hand
                // and the previous eye still sees the withdrawing wrist.
                if(Folding&&!HoldingWrist&&Above.Z>Lower.Z&&FMath::PointDistToSegment(Pivot,Above,Wrist)>=.96*R) {
                    auto MaskedOnReturn=[&](V At) {
                        const double Low=FMath::PointDistToSegment(Pivot,Lower,At);
                        return Low<.96*R&&FMath::PointDistToSegment(Pivot,Above,At)>Low;
                    };
                    const bool GuardPalm=Player.Flexor.Active&&Player.Flexor.Palm>0.&&MaskedOnReturn(Player.Flexor.At(1.))&&
                        !World->LineTraceTestByChannel(Above,Player.Flexor.At(1.),ECC_Camera,Sight);
                    if((MaskedOnReturn(Wrist)||GuardPalm)&&!World->LineTraceTestByChannel(Above,Wrist,ECC_Camera,Sight)&&
                       Sweep(Above).Equals(Above,.01)&&!World->LineTraceTestByChannel(Above,Rival.Pos(),ECC_Camera,Sight)) {
                        LiftingEye=false;
                        HoldingWrist=true;
                        // The wrist can retreat over the top of the frame
                        // while the low boom still hides a hand. Keep the
                        // cleared seat and release only the excess tilt.
                        const V Front=Dir(Framing.Vector());
                        auto ScreenHeight=[&](V At) {
                            return FMath::RadiansToDegrees(FMath::Atan2(At.Z-Above.Z,(At-Above)|Front));
                        };
                        const double HandLevel=ScreenHeight(Wrist),FoeLevel=ScreenHeight(Rival.Pos());
                        double Bottom=FMath::Min(HandLevel,FoeLevel);
                        if(Player.Flexor.Active&&Player.Flexor.Palm>0.)
                            Bottom=FMath::Min(Bottom,ScreenHeight(Player.Flexor.At(1.)));
                        const double Tilt=FMath::Min(Bottom+RimAngle,FMath::Max(HandLevel,FoeLevel)-RimAngle);
                        WristTrim=FMath::Min(PriorTrim,View.Pitch-Tilt);
                    }
                }
            }
        }
    }
    if(LookingDown&&Passing&&Player.Hide&&Player.Hide->IsVisible()) {
        const FBox Pose=Player.Hide->Bounds.GetBox();
        const V Ray=Framing.Vector();
        const double Rear=((Root-Pose.GetCenter())|Ray)+(Ray.GetAbs()|Pose.GetExtent());
        const double Depth=(Root-NearFace)|Ray;
        if(Pose.ExpandBy(R).IsInsideOrOn(Root)&&Rear+1.6*R>Depth) {
            // Use the lowest line that clears both the roof and the
            // shoulder. Leave the normal aiming offset on the open side.
            const double Side=(Camera-Root)|Right;
            const V Bias=Right*FMath::Clamp(Side,-1.04*R,1.04*R);
            const double Range=FMath::Min(Back,4.85*R);
            // A roof can expose the whole centre plane yet hide the
            // lower flank on the camera side of the core.
            const V LowFlank=Root-(Dir(Ray)+Up).GetSafeNormal()*R;
            bool PastRoof=false;
            FHitResult RoofBlock;
            for(double Fall=32.;Fall<=74.;Fall+=6.) {
                const V RoofEye=Pivot+Bias-Rot(-Fall,Framing.Yaw,0.).Vector()*Range;
                if(!Sweep(RoofEye).Equals(RoofEye,.01)||
                    World->LineTraceTestByChannel(RoofEye,Root,ECC_Visibility,Query)) continue;
                // Keep the first clear centre if a higher lane is
                // covered or the eye cannot cross to it.
                if(PastRoof&&(World->LineTraceTestByChannel(RoofEye,LowFlank,ECC_Visibility,Query)||
                    World->SweepSingleByChannel(RoofBlock,Camera,RoofEye,FQuat::Identity,ECC_Camera,Probe,Query))) continue;
                HighEye=RoofEye;
                LiftingEye=true;
                if(PastRoof||Held||Departing||Recoiling) break;
                if(!World->LineTraceSingleByChannel(RoofBlock,RoofEye,LowFlank,ECC_Visibility,Query)||
                   RoofBlock.GetComponent()!=Screen.GetComponent()) break;
                PastRoof=true;
            }
        }
    }
    const bool LockedWrist=Targeting()&&!Held&&!WatchingScout()&&Rival.Body&&Rival.Flexor.Active;
    TOptional<V> CutFocus;
    if(LockedWrist&&Player.CutCenter!=INDEX_NONE) {
        if(auto* Limb=Cast<Skin>(Player.Torn.Get());Limb&&Limb->IsVisible()) {
            const auto* CutSection=Limb->GetProcMeshSection(0);
            if(CutSection&&CutSection->ProcVertexBuffer.IsValidIndex(Player.CutCenter))
                CutFocus=Limb->GetComponentTransform().TransformPosition(CutSection->ProcVertexBuffer[Player.CutCenter].Position);
        }
    }
    const bool Separating=CutFocus.IsSet()&&Rival.Connected&&Rival.Receiver.Get()==Player.Body&&Rival.ShoulderOpen()>0.;
    // Tearing detaches the piece before the striking wrist returns.
    // Keep the last loaded spot in the visibility test until the
    // shoulder starts closing. Never steer aim after a flying piece.
    if(Separating) LastReleasePoint=CutFocus;
    else if(!LockedWrist||!Rival.Connected||Rival.Receiver.Get()!=Player.Body||
            Player.CutCenter==INDEX_NONE||Rival.Recovery<FCreature::CollarClose)
        LastReleasePoint.Reset();
    const auto& ReleasePoint=CutFocus.IsSet()?CutFocus:LastReleasePoint;
    // A wall can squeeze the locked eye against the player's flank
    // while the centre trace still clears. Use the same high shoulder
    // as a boxed guard, leaving the wrist and guard their own view.
    const bool OpenFight=FreeLock&&LookingDown&&Tune.CameraPair>0.&&!WatchingScout()&&Rival.Body&&
        !Passing&&!Departing&&!Recoiling&&!HoldingWrist&&!ThreateningWrist&&!Separating&&GripRecoil<=0.f;
    const bool BoxedPair=OpenFight&&Restricted&&(V::DistSquared(Camera+Motion,Root)<Radius*Radius||
        (PriorTrim>0.&&V::DistSquared(NearFace,Pivot)<Radius*Radius));
    if(BoxedPair&&!LiftingEye) {
        FCollisionQueryParams Sight=Query;
        Sight.AddIgnoredComponent(Rival.Body);
        const V Support=StreetLens::Shoulder(Rival.Pos(),Rival.Radius());
        LookOver(Rival.Pos(),Support,Sight);
        if(!LiftingEye&&Screen.IsValidBlockingHit()&&FMath::Abs(Screen.Normal.Z)<.5)
            LookOver(Rival.Pos(),Support,Sight,&Screen);
    }
    const bool PitchFollow=Dt>0.&&(LiftingEye||(PriorTrim>0.&&Lens.Pitch<0.));
    if(PitchFollow) {
        double Down=LiftingEye?FMath::Max(.0,View.Pitch-(HighFocus-HighEye).Rotation().Pitch):OrbitTrim;
        if(Targeting()&&(!LiftingEye||Down<PriorTrim)) {
            // When the lock turns faster than the elevated boom can
            // clear a roof, levelling too soon loses the lower gate.
            // Wait for the swept eye to come round before levelling.
            const V Offset=Root-(Camera+Motion);
            const double Along=Offset|Rot(0.,Framing.Yaw,0.).Vector();
            const double Elevation=FMath::RadiansToDegrees(FMath::Atan2(Offset.Z,Along));
            // A new wrist seat can also be below the current eye.
            // Let the lens follow it only to the same centre gate
            // that the swept step has to clear before recovery.
            Down=FMath::Max(Down,View.Pitch-Elevation-(LiftingEye?StreetLens::LockRim(Along,Offset.Z):10.));
            // The fist and wound can straddle a post. Levelling while
            // they separate can consume the whole lateral stride margin.
            // Follow their midpoint from the swept eye, within the same
            // pitch budget. Mouse aim and the collision sweeps stay put.
            if(Separating) {
                const V Midpoint=(*CutFocus+Rival.Flexor.At(1.))*.5-(Camera+Motion);
                const double Reach=Midpoint|Rot(0.,Framing.Yaw,0.).Vector();
                if(Reach>0.) Down=FMath::Max(Down,View.Pitch-FMath::RadiansToDegrees(FMath::Atan2(Midpoint.Z,Reach)));
            }
            // The slab can break before the supporting wrist unloads.
            // Keep the existing elevation through the same compression
            // that drives the arm. The player still controls aim.
            if(HoldingWrist) Down=FMath::Max(Down,WristTrim);
        }
        OrbitTrim=FMath::Clamp(Down,FMath::Max(.0,PriorTrim-90.*Dt),PriorTrim+108.*Dt);
        Framing.Pitch=FMath::Max(-76.,View.Pitch-OrbitTrim);
    }
    // At arm's length the projected rear feet and a lifted wrist
    // can sit well outside the core sphere. Intersect the interval
    // each vertex permits in the lens plane. Preserve mouse rotation.
    const double Span=R*(Player.UsesPads()?2.08:3.72);
    const V Start=Goal;
    const auto LensToWorld=Framing.Quaternion();
    double L=-DBL_MAX,H=DBL_MAX,B=-DBL_MAX,T=DBL_MAX;
    const double Half=FMath::Tan(FMath::DegreesToRadians(StreetLens::FOV*.5))*.917;
    // A short boom opens the lens. Project both limiting gates
    // once and interpolate a conservative interval per eye.
    const double Wide=FMath::Tan(FMath::DegreesToRadians(StreetLens::MaxFOV*.5))*.917;
    double WideL=-DBL_MAX,WideH=DBL_MAX,WideB=-DBL_MAX,WideT=DBL_MAX;
    // The swept eye can end up far from the original orbit goal.
    // Reuse the projected skin for the final clear positions too.
    auto Aperture=[&](V Subject) {
        return FMath::Tan(FMath::DegreesToRadians(StreetLens::OrbitFOV(Subject,R)*.5));
    };
    auto FrameGate=[&](V Subject) {return Aperture(Subject)*.917;};
    auto CentreWidth=[&](V Subject) {return Aperture(Subject)*.85;};
    // Keep room for both bodies while tracking a rival. With free
    // aim the whole aperture is available to skirt nearby cover.
    const double InnerAspect=Targeting()?16./9.:StreetLens::Aspect;
    auto FrameHeight=[&](double U) {return FMath::Lerp(Half/InnerAspect,Wide/StreetLens::Aspect,U);};
    auto FrameLoss=[&](V D,V Subject,double Gate,double CentreGate=.68) {
        const double U=(Gate-Half)/(Wide-Half);
        const double Width=FMath::Max(FMath::Lerp(L,WideL,U)-D.Y,D.Y-FMath::Lerp(H,WideH,U));
        const double Height=FMath::Max(FMath::Lerp(B,WideB,U)-D.Z,D.Z-FMath::Lerp(T,WideT,U));
        return FMath::Max(.0,Width+D.X*Gate)
            +FMath::Max(.0,Height+D.X*FrameHeight(U))
            +FMath::Max(.0,FMath::Abs(Subject.Y)-CentreGate*Subject.X)
            +FMath::Max(.0,FMath::Abs(Subject.Z)-CentreSlope*Subject.X);
    };
    if(Framed.X*.398-FMath::Abs(Framed.Z)<Span||Framed.X*.708-FMath::Abs(Framed.Y)<Span) {
        const FTransform Eye(LensToWorld,Goal);
        for(auto* Body:{Player.Hide,Player.Tendon,Player.Legs}) {
            if(!Body||!Body->IsVisible()) continue;
            // The core can already be at a new spawn before its
            // skin is rebuilt. Frame only the pose at this location.
            if(!Body->Bounds.GetBox().ExpandBy(R).IsInsideOrOn(Root)) continue;
            const auto Local=Body->GetComponentTransform().GetRelativeTransform(Eye);
            // Maw and Strider keep the legs and toes in two separate
            // mesh sections outside the central skin.
            for(int Section=0;Section<(Body==Player.Legs?2:1);++Section) {
                const auto* MeshData=Body->GetProcMeshSection(Section);
                if(!MeshData) continue;
                for(const auto& Vertex:MeshData->ProcVertexBuffer) {
                    const V D=Local.TransformPosition(Vertex.Position);
                    const double Width=Half*D.X;
                    const double Height=Width/(Body==Player.Legs?StreetLens::Aspect:InnerAspect);
                    const double Side=Body==Player.Legs?Height*16./9.:Width;
                    L=FMath::Max(L,D.Y-Side);H=FMath::Min(H,D.Y+Side);
                    B=FMath::Max(B,D.Z-Height);T=FMath::Min(T,D.Z+Height);
                    const double Full=Wide*D.X;
                    WideL=FMath::Max(WideL,D.Y-Full);
                    WideH=FMath::Min(WideH,D.Y+Full);
                    WideB=FMath::Max(WideB,D.Z-Full/StreetLens::Aspect);
                    WideT=FMath::Min(WideT,D.Z+Full/StreetLens::Aspect);
                }
            }
        }
        if(L>0.||H<0.||B>0.||T<0.) {
            const double Retreat=FMath::Max3(.0,(L-H)*.5/Half,(B-T)*.5*InnerAspect/Half);
            double Best=DBL_MAX,BestMiss=DBL_MAX;
            auto PlaceEye=[&](V Shift) {
                const V Corrected=Sweep(Start+LensToWorld.RotateVector(Shift));
                if(V::DistSquared(Corrected,Pivot)<FMath::Square(1.46*R)) return;
                const V D=LensToWorld.UnrotateVector(Corrected-Start);
                const V Subject=LensToWorld.UnrotateVector(Root-Corrected);
                const double Miss=FrameLoss(D,Subject,FrameGate(Subject));
                const double Error=Miss*27.+D.Size()+V::Dist(Corrected,Camera)*.56;
                if(Error<Best) {Best=Error;Goal=Corrected;BestMiss=Miss;}
                return;
            };
            PlaceEye(V::ZeroVector);
            PlaceEye(LensToWorld.UnrotateVector(Camera+Motion-Start));
            for(double Extra:{.0,.38,.84,1.35,2.1,3.2}) {
                const double Distance=Retreat+Extra*R;
                const double Room=Distance*Half;
                const double Side=FMath::Clamp(.0,L-Room,H+Room);
                const double Rise=FMath::Clamp(.0,B-Room/InnerAspect,T+Room/InnerAspect);
                PlaceEye(V(-Distance,Side,Rise));
                // A mast may block the direct retreat. Slide inside
                // the same projection interval on either side of it.
                PlaceEye(V(-Distance,L-Room,Rise));
                PlaceEye(V(-Distance,H+Room,Rise));
                PlaceEye(V(-Distance,Side,B-Room/InnerAspect));
                PlaceEye(V(-Distance,Side,T+Room/InnerAspect));
                // A corner can block a retreat on either camera axis
                // alone. Test the corners of the same legal rectangle
                // before accepting an eye that cuts through the feet.
                for(double Y:{L-Room,H+Room})
                    for(double Z:{B-Room/InnerAspect,T+Room/InnerAspect})
                        PlaceEye(V(-Distance,Y,Z));
            }
            if(BestMiss>1.) {
                // A very close corner leaves little room for a retreat.
                // Explore the full height of the wider gate at this depth.
                for(double Distance:{0.,.42*R,-.42*R}) {
                    const double Room=Distance*Wide;
                    for(double Y:{WideL-Room,WideH+Room,.5*(WideL+WideH)})
                        for(double Z:{WideB-Room/StreetLens::Aspect,WideT+Room/StreetLens::Aspect,.5*(WideB+WideT)})
                            PlaceEye(V(-Distance,Y,Z));
                }
            }
            if(ControlRun&&BestMiss>1.)
                UE_LOG(LogTemp,Display,TEXT("View clipped %d base %s choice %s missing %.2f interval %.1f %.1f %.1f %.1f"),
                    Frame-48,*Framing.UnrotateVector(Root-Start).ToCompactString(),*Framing.UnrotateVector(Root-Goal).ToCompactString(),BestMiss,L,H,B,T);
        }
    }
    // Resolve continuity after framing. A clear eye at the other
    // side of a post is not a clear path to it. Carry the last
    // relative boom through the mouse turn and walk along the chord.
    // Always sweep from the body and require room for the whole core.
    // A lock turn is still a physical camera move. When a panel
    // shortens the boom, sweep the eye and test the shoulder sight
    // lines just as in free look. Keep the chosen aim in both modes.
    // A block can fracture on the hit. The camera must complete
    // its move back to the shoulder after the load disappears.
    if(Dt>0.&&Back>R) {
        const V Relative=Lens.UnrotateVector(Camera+Motion-Root);
        // LockYaw can ease the lens toward the open side of a slab.
        // Re-applying that correction to the eye on each tick fights
        // the pan, especially at high refresh rates. A carried load
        // follows the swept world-space eye and the carrier's motion.
        auto Carry=Framing;
        if(PitchFollow) Carry.Pitch=View.Pitch-PriorTrim;
        const V PriorEye=Targeting()?Camera+Motion:Root+Carry.RotateVector(Relative);
        const double MaxSlew=StreetLens::OrbitStep(R,Dt);
        // Clear endpoints can straddle the end of a signal arm.
        // Sweep the actual eye chord even when the body ray is
        // clear and motion relative to the body is within budget.
        // At a convex edge, a tangent to first contact can hold us
        // much further back than necessary. Test shorter corrections
        // against the same full probe, always keeping a clear chord.
        // In a narrow lane the body can push the eye inside the
        // normal framing range. Follow the turn along the surface of
        // the back until the ordinary shoulder orbit fits again.
        // A passing coach can squeeze the free eye closer than one
        // radius in the aim direction. Keep the same swept tangent
        // around the back instead of jumping to the road below it.
        // A wall at the shoulder can leave the lens closer in depth
        // than one radius while still outside the body. Sweep back
        // out from that eye as well when the wall clears.
        const bool Beside=Relative.X<0.&&Relative.Size()>=R;
        // A tight corner can hold the eye beside the ribs as the mouse
        // turns past the body. The sign of depth no longer tells us
        // whether the previous eye needs a sweep.
        const bool OnFlank=!Targeting()&&!Passing&&!Held&&!Departing&&!Recoiling&&
            FMath::Abs(Relative.X)<R&&Relative.SizeSquared()>=R*R&&Relative.SizeSquared()<Radius*Radius;
        const bool AgainstBack=OnFlank||((Targeting()||Passing||Beside)&&Relative.Size()<1.46*R+MaxSlew);
        auto SlideEye=[&](V At) {
            if(AgainstBack) {
                const V Out=(PriorEye-Root).GetSafeNormal(1.e-6,-Lens.Vector());
                // Project the part of the pan we can actually travel.
                // Projecting the far shoulder first pushes a short step
                // out into the wall and floor, pinning the eye there.
                const V Step=(At-PriorEye).GetClampedToMaxSize(MaxSlew);
                // The wall and the floor can hold the eye at once.
                // Keep the entire step in the exterior half-space of
                // the core, using the room already between it and the
                // lens when turning around the exposed flank.
                const double Lift=OnFlank?R-Relative.Size():FMath::Max(.0,R-Relative.Size());
                At=PriorEye+(Step+Out*FMath::Max(.0,Lift-(Step|Out))).GetClampedToMaxSize(MaxSlew);
            }
            FHitResult Stop;
            if(!World->SweepSingleByChannel(Stop,Camera,At,FQuat::Identity,ECC_Camera,Probe,Query)||
               Stop.bStartPenetrating) return At;
            const V Touch=Stop.Location+(Camera-Stop.Location).GetClampedToMaxSize(.25);
            V Clear=Touch+V::VectorPlaneProject(At-Touch,Stop.Normal)+Stop.Normal*.25;
            // The tangent can end behind another post. Use the
            // clear part of the slide instead of staying against the
            // first face until the player turns past the shoulder.
            FHitResult Corner;
            if(World->SweepSingleByChannel(Corner,Camera,Clear,FQuat::Identity,ECC_Camera,Probe,Query))
                Clear=Corner.bStartPenetrating?Touch:
                    Corner.Location+(Camera-Corner.Location).GetClampedToMaxSize(.25);
            for(int k=0;k<3&&V::DistSquared(Clear,At)>1.;++k) {
                const V Candidate=(At+Clear)*.5;
                // Use the same closest sweep as the first two hits. At
                // a thin shelf lip the any-hit query can miss a second
                // upright even with the lens inside it at the far end.
                FHitResult Rim;
                if(World->SweepSingleByChannel(Rim,Camera,Candidate,FQuat::Identity,ECC_Camera,Probe,Query)||
                   World->OverlapBlockingTestByChannel(Candidate,FQuat::Identity,ECC_Camera,Probe,Query)) At=Candidate;
                else Clear=Candidate;
            }
            return Clear;
        };
        // A locked eye can rise beyond twice the chase distance to
        // clear a roof. A change of pace shortens the requested boom,
        // but the previous shot still counts while it frames the core.
        const bool Tracking=AgainstBack||(Relative.X<-R&&
            (Relative.Size()<Back*2.||(Targeting()&&
                StreetLens::CoreFits(-Relative,R,StreetLens::OrbitFOV(-Relative,R)))));
        V Target=Goal;
        // An empty upward strike has no wall to guide the shoulder.
        // Spend only the room above the actual feet, keeping the same
        // depth and the player's bearing. Stay in the ordinary lane if
        // a step would put a new target under the cursor.
        if(FreePunch&&Tracking&&!Restricted&&!Passing&&Goal==Start&&L!=-DBL_MAX&&
           (Goal.Z<Root.Z||PunchReturn.IsSet())&&!HuntSubject()) {
            const V PunchTip=PunchReturn.IsSet()?*PunchReturn:Player.StrokePoint(1.,1.);
            const double PunchGap=StreetLens::CastGap(Goal,Root,Pivot,PunchTip).Size();
            if(PunchGap<.82*R) {
                const double Reach=Player.ShoulderOpen();
                // Easing the mouse down releases the vertical lift.
                // Keep only the side travel already earned by the blow.
                const double Side=FMath::Min(H,2.*R+Framed.Y);
                const double Keep=PunchReturn.IsSet()?FMath::Min(Side,Relative.Y+Framed.Y):0.;
                const double Width=FMath::Max(Keep,Side*FMath::SmoothStep(.0,.82*R,Root.Z-Goal.Z));
                const double Rise=FMath::Max(.0,FMath::Min(T,(Root.Z-Goal.Z)/FMath::Max(.24,Framing.RotateVector(Up).Z)));
                const V High=Goal+Framing.RotateVector(V(0.,Width,Rise))*Reach;
                const V PunchEye=PriorEye+(High-PriorEye).GetClampedToMaxSize(MaxSlew);
                auto ClearPunch=[&](V At) {
                    const V BodyAt=Framing.UnrotateVector(Root-At);
                    if(FrameLoss(Framing.UnrotateVector(At-Start),BodyAt,FrameGate(BodyAt))>0.||
                       StreetLens::CastGap(At,Root,Pivot,PunchTip).Size()<=PunchGap||
                       !Sweep(At).Equals(At,.01)||
                       World->SweepTestByChannel(Camera,At,FQuat::Identity,ECC_Camera,Probe,Query)||
                       Trace(At,PunchTip,0.,Player.Body).bBlockingHit) return false;
                    TGuardValue<V> PreviewEye(Camera,At);
                    TGuardValue<Rot> PreviewLens(Lens,Framing);
                    return WindupDirection(Player).Equals(View.Vector(),.0001);
                };
                // Reject a blocked destination before starting the pan.
                if(Width>0.&&(Rise>0.||Keep>0.)&&ClearPunch(High)&&(PunchEye==High||ClearPunch(PunchEye))) Target=PunchEye;
            }
        }
        if(LiftingEye) Target=HighEye;
        else if(HoldingWrist) Target=PriorEye;
        else if(Tracking&&Targeting()&&!Held&&GripRecoil<=0.f&&!WatchingScout()&&!Counter.Turning()&&
                !ThreateningWrist&&ShoulderMix==1.&&Rival.Body) {
            // Test the ordinary shoulder every frame. A clear view from the
            // flank is not a reason to return behind the same vehicle.
            const V MarkedCentre=Rival.Pos();
            if(Restricted&&!Departing&&!Recoiling&&!Passing&&Target==Goal) {
                // A shortened boom can outlast the lock blend. Pay the
                // remaining shoulder travel from the last published eye.
                // Keep the full depth correction and the commanded turn.
                const double Delta=((Goal-Root)|Right)-Relative.Y;
                const double Step=StreetLens::LockOffset*R*Dt/StreetLens::ShoulderTime;
                if(FMath::Abs(Delta)>Step) {
                    const V Eye=Goal-Right*(Delta-FMath::Clamp(Delta,-Step,Step));
                    const V Near=Framing.UnrotateVector(Root-Eye);
                    const V Far=Framing.UnrotateVector(MarkedCentre-Eye);
                    if(FMath::Abs(Near.Y)+1.55*R<=.733*Near.X&&FMath::Abs(Near.Z)+1.53*R<=.41*Near.X&&
                       FMath::Abs(Far.Y)+Rival.Radius()<=.733*Far.X&&FMath::Abs(Far.Z)+Rival.Radius()<=.398*Far.X&&
                       !World->SweepTestByChannel(Pivot,Eye,FQuat::Identity,ECC_Camera,Probe,Query)&&
                       !World->SweepTestByChannel(Camera,Eye,FQuat::Identity,ECC_Camera,Probe,Query)&&
                       !World->LineTraceTestByChannel(Eye,Root,ECC_Visibility,Query)&&
                       !Trace(Eye,MarkedCentre,0.,Player.Body,Rival.Body).bBlockingHit)
                        Target=Eye;
                }
            } else if(!Restricted&&Coachwork.Contains(Trace(Goal,MarkedCentre,0.,Player.Body,Rival.Body).GetComponent())) {
                const V Local=Framing.UnrotateVector(Root-Goal);
                const double Width=FMath::Min(3.*R,.733*Local.X-1.55*R);
                const double PriorSide=Relative.Y<0.?-1.:1.;
                if(Width>FMath::Abs(Local.Y)&&FMath::Abs(Local.Z)+1.53*R<=.41*Local.X)
                    for(double Side:{PriorSide,-PriorSide}) {
                        const V Eye=Goal+Right*(Local.Y+Side*Width);
                        const V Subject=Framing.UnrotateVector(Root-Eye);
                        auto Open=[&](V Mark) {
                            const V D=Framing.UnrotateVector(Mark-Eye);
                            return FMath::Abs(D.Y)<=.733*D.X&&FMath::Abs(D.Z)<=.398*D.X&&
                                StreetLens::CastGap(Eye,Root,Pivot,Mark).Size()>.82*R&&
                                !Trace(Eye,Mark,0.,Player.Body,Rival.Body).bBlockingHit;
                        };
                        // Keep an earned flank while a real forepaw is exposed.
                        // Only the centre can start a pan or uncover the lock.
                        const bool Centre=Open(MarkedCentre);
                        bool Keep=false;
                        if(!Centre&&Relative.Y*Side>OpenLimit*R&&Rival.UsesPads())
                            for(int k=0;k<2&&!Keep;++k) if(!(Rival.Severed&(1<<k))&&Rival.Feet.IsValidIndex(6+k))
                                Keep=Open(Rival.Feet[6+k]);
                        if((!Centre&&!Keep)||(L!=-DBL_MAX&&
                           FrameLoss(Framing.UnrotateVector(Eye-Start),Subject,FrameGate(Subject))>0.)||
                           World->LineTraceTestByChannel(Eye,Root,ECC_Visibility,Query)||
                           World->SweepTestByChannel(Pivot,Eye,FQuat::Identity,ECC_Camera,Probe,Query)||
                           World->SweepTestByChannel(Camera,Eye,FQuat::Identity,ECC_Camera,Probe,Query)) continue;
                        // Supply a destination only. The ordinary eye sweep and
                        // step resolver still own the next reachable position.
                        Target=Eye;
                        if(Centre) break;
                    }
            }
        }
        else if(Passing) {
            // Slide along the near face. A normal retraction stops at
            // the minimum radius exactly when the nose passes the lens.
            // Aim for the outside of the shoulder instead.
            const double ShoulderSide=Relative.Y<0.?-1.:1.;
            const V SideEye=Pivot+(Right*(ShoulderSide*.60)-Framing.Vector())*Back;
            const V NearSide=Sweep(SideEye);
            Target=NearFace;
            if(V::Dist(Pivot,NearSide)>V::Dist(Pivot,NearFace)&&
                V::Dist(Pivot,NearSide)<V::Dist(Pivot,NearFace)*1.5) Target=NearSide;
            // A sweep can return exact tangency. Give the close orbit
            // the same stand-off as SlideEye before the next sweep.
            if(AgainstBack&&Target!=SideEye) Target+=(Pivot-Target).GetClampedToMaxSize(.25);
            // Preserve the usual off-centre view while it clears the
            // bonnet. Lead the crossing by the time needed to retract.
            const V Outer=Pivot+(Right*(ShoulderSide*.73)-Framing.Vector())*Back;
            const double Steps=FMath::Max(1.,V::Distance(PriorEye,NearFace)/MaxSlew);
            const V Shift=(Screen.GetComponent()->GetPhysicsLinearVelocity()*Dt-Motion)*Steps;
            if(!World->LineTraceTestByChannel(Outer-Shift,Root-Shift,ECC_Visibility,Query)&&
                !World->LineTraceTestByChannel(Outer,Root,ECC_Visibility,Query))
                Target=World->LineTraceTestByChannel(Goal,Root,ECC_Visibility,Query)?Outer:Goal;
        }
        // A short boom can run out of room on the throwing side
        // while the mouse pans past the load. Only cross an already
        // screened shoulder, and only for a clear, swept destination.
        // A live strike still owns the choice of tangent.
        auto* CrossingLoad=Recoiling?Recoiling:Departing;
        if(Tracking&&Restricted&&!Passing&&!CastTouch&&CrossingLoad&&(Recoiling||CrossingLoad==LaunchedDebris.Get())) {
            const V Mark=CrossingLoad->Bounds.Origin;
            const double Bank=(Mark-Root)|Right;
            const V Toward=Right*FMath::Sign(Bank);
            const double CrossingTurn=Bank*FMath::FindDeltaAngleDegrees(Lens.Yaw,Framing.Yaw);
            auto Screened=[&](V At){return StreetLens::CastGap(At,Root,Pivot,Mark).Size()<.82*R;};
            auto CrossTo=[&](V Other) {
                if(!Sweep(Other).Equals(Other,.01)||!SlideEye(Other).Equals(Other,.01)||
                    Trace(Other,Mark,0.,Player.Body,CrossingLoad).bBlockingHit) return;
                // The falling load and the actual strike must clear together.
                if(Recoiling) {
                    const V Spot=ReleaseView.Contact;
                    if(StreetLens::CastGap(Other,Root,Pivot,Spot).Size()<.82*R) return;
                    const auto Edge=Trace(Other,Spot,0.,Player.Body,Recoiling);
                    if(Edge.bBlockingHit&&!(V::DistSquared(Edge.ImpactPoint,Spot)<1.)) return;
                }
                Target=Other;
                PassShoulder=true;
            };
            const V Offset=Framing.UnrotateVector(Target-Root);
            const double Room=LoadRoom(-Offset.X);
            if(Room>0.&&Bank*Offset.Y<0.&&CrossingTurn<0.&&Screened(PriorEye)&&Screened(Target)) {
                const V Mid=Target-Right*Offset.Y;
                const V Other=Mid+Toward*Room;
                if(Screened(Sweep(Mid-Toward*Room))&&!Screened(Other)) CrossTo(Other);
            }
            // Before the crossing, a shelf can pin the eye on this side.
            // Test the nearest clear depth across the back so the retreat
            // leaves as much of the step as possible for lateral travel.
            if(!Recoiling&&CrossingTurn>0.&&FMath::Abs(Bank)<R&&Screened(PriorEye)&&
               Screened(PriorEye+(Target-PriorEye).GetClampedToMaxSize(MaxSlew))) {
                const double StartDepth=(Root-PriorEye)|Framing.Vector();
                const double EndDepth=FMath::Min(Back,StartDepth+1.55*R);
                const V NearSide=Root-Framing.Vector()*StartDepth+Toward*LoadRoom(StartDepth);
                auto FarSide=[&](double Depth){return Root-Framing.Vector()*Depth-Toward*LoadRoom(Depth);};
                auto Sealed=[&](double Depth){return Screened(FarSide(Depth));};
                if(LoadRoom(StartDepth)>0.&&EndDepth>=StartDepth&&!Sealed(EndDepth)&&!Sweep(NearSide).Equals(NearSide,.01))
                    CrossTo(FarSide(Sealed(StartDepth)?Bracket(StartDepth,EndDepth,5,Sealed).Value:StartDepth));
            }
        }
        if(Tracking) Goal=SlideEye(Target);
        const V Reachable=Goal;
        // A falling panel may hide the soles before it cuts across
        // the centre ray. Anticipate its travel over a few frames.
        // Predicted boxes only steer the search. Every proposed eye
        // still needs a free chord through the live collision shapes.
        struct FPanel {
            FTransform Future;
            FBox Box;
            bool Moving;
            const UPrimitiveComponent* Surface;
        };
        TArray<FPanel,TInlineAllocator<8>> Panels;
        const double PanelLead=FMath::Min(6.,.145/Dt);
        // Thin moving sheets can fill the image even with the arm
        // fully extended. Test their silhouette before the boom shortens.
        if(Tracking&&WallView<.05) {
            const V Mid=(Root+Camera)*.5;
            const double Range=V::Distance(Mid,Camera)+2.25*R;
            for(const auto& [Key,Panel]:RigidReceivers) {
                // Match the live sight query. The player's own sphere
                // covers every ray endpoint and masks every other risk.
                if(!Panel.Continuous||Panel.Step!=Frame||Panel.Cable||!Key.IsValid()||Key.Get()==Player.Body||Key.Get()==Held||
                    Panel.Local.GetExtent().GetMax()<R*.58) continue;
                const auto& End=Panel.End;
                if(Panel.Local.ComputeSquaredDistanceToPoint(End.InverseTransformPosition(Mid))>Range*Range) continue;
                // The lens and its nine sight lines follow the player.
                // Predict the sheet in that same moving frame, including
                // the descent from a glide or the last stride into cover.
                const V Shift=(End.GetLocation()-Panel.Start.GetLocation()-Motion)*PanelLead;
                FQuat Delta=End.GetRotation()*Panel.Start.GetRotation().Inverse();
                if(Delta.W<0.) Delta=Delta*(-1.);
                const V Arc=(Delta.ToRotationVector()*PanelLead).GetClampedToMaxSize(.62);
                const FQuat Spin=FQuat::MakeFromRotationVector(Arc);
                const FTransform Future(Spin*End.GetRotation(),End.GetLocation()+Shift);
                if(!Restricted&&!Targeting()) {
                    // Ignore nearby panels that miss the player's entire
                    // projected width. A corner of the local box alone
                    // does not justify opening a new camera search.
                    const V Eye=Future.InverseTransformPosition(Reachable);
                    const V Subject=Future.InverseTransformPosition(Root);
                    if(!FMath::LineBoxIntersection(Panel.Local.ExpandBy(.72*R),Eye,Subject,Subject-Eye)) continue;
                }
                Panels.Add({Future,Panel.Local,!Shift.IsNearlyZero()||!Arc.IsNearlyZero(),Key.Get()});
            }
        }
        // A fallen pedestrian yields to the boom. A torso at the eye,
        // however, can cover the entire image between visibility rays.
        // Crowd bodies do not retract the whole boom. Keep the near
        // lens clear of the active capsule on both sides of a fall.
        struct FNearCapsule {
            V A,B;
            double LimbRange;
        };
        TArray<FNearCapsule,TInlineAllocator<12>> NearBodies;
        auto IncludeCapsule=[&](const UCapsuleComponent* Bone) {
            if(!Bone||!Bone->IsRegistered()) return;
            const V Mid=Bone->GetComponentLocation();
            const double LimbHalf=Bone->GetScaledCapsuleHalfHeight();
            const double Width=Bone->GetScaledCapsuleRadius();
            const double LimbRange=Width+Probe.GetSphereRadius();
            if(V::DistSquared(Mid,PriorEye)>FMath::Square(LimbHalf+2.*LimbRange+MaxSlew)&&
               V::DistSquared(Mid,Reachable)>FMath::Square(LimbHalf+2.*LimbRange)) return;
            const V Stem=Bone->GetUpVector()*(LimbHalf-Width);
            NearBodies.Add({Mid-Stem,Mid+Stem,LimbRange});
        };
        if(Tracking) for(const auto& Human:Crowd) {
            if(!Human.Down&&!Human.Escaped&&Human.Bones.IsEmpty()&&Human.Body&&Human.Body->IsQueryCollisionEnabled())
                IncludeCapsule(Human.Body);
            for(auto* Member:Human.Bones) IncludeCapsule(Cast<UCapsuleComponent>(Member));
        }
        auto NearMask=[&](V At,const FCollisionQueryParams& Sight,double Block) {
            // A valance can clear both fighters yet hide the incoming
            // arm. Sample the near part of the actual view on each
            // side. Prefer a clear shoulder to an eye against fabric.
            const double Depth=FMath::Min(3.*R,.48*V::Dist(At,Root));
            // A side wall can enter the shoulder view beyond half the
            // boom. Follow the middle row to the near end of the
            // core. Keep high and low rays near the eye.
            const double ShoulderDepth=FMath::Clamp(((Root-At)|Framing.Vector())-R,Depth,3.*R);
            for(double Side:{-.40,.40}) for(double Height:{-.19,0.,.19}) {
                const V End=At+Framing.RotateVector(V(1.,Side,Height))*(Height==0.?ShoulderDepth:Depth);
                FHitResult Edge;
                if(World->LineTraceSingleByChannel(Edge,At,End,ECC_Visibility,Sight))
                    Block+=.53*(1.-Edge.Time*Edge.Time);
            }
            return Block;
        };
        // When the whole shoulder can fit behind a moving panel,
        // keep the near edges of the frame clear too. Otherwise the
        // pan can slide along the back of a shop fitting even while
        // every ray through the centre of the animal remains clear.
        const bool ScreenRisk=!Guarding&&Panels.ContainsByPredicate([&](const FPanel& P){
            if(!P.Moving||P.Box.GetExtent().GetMax()<R) return false;
            // A receding sheet can clear the entire view on its own.
            // Only steer ahead of something entering the shoulder lane.
            const V From=P.Future.InverseTransformPosition(PriorEye);
            const V To=P.Future.InverseTransformPosition(Root);
            return FMath::LineBoxIntersection(P.Box.ExpandBy(.72*R),From,To,To-From);
        });
        // A post beside the ribs may cover only the near foreleg.
        // Follow the actual bend and print across a side-on stall.
        const bool AcrossArm=Tracking&&Restricted&&!Targeting()&&!Held&&Strand.Grip<=0.&&
            Player.UsesPads()&&!Player.Severed&&Player.Plants.Num()&&FMath::Abs(Player.Facing|Right)>.5;
        const int NearFore=V::DistSquared(Strand.Paws[1].Hinge,PriorEye)<
            V::DistSquared(Strand.Paws[0].Hinge,PriorEye)?1:0;
        const auto& NearPaw=Strand.Paws[NearFore];
        const double PrintSide=AcrossArm&&(Player.SupportMask&(1<<(6+NearFore)))?
            FMath::Sign((NearPaw.Ankle-Root)|Right):0.;
        // A broad planted hand can project past both the wrist and its
        // ankle rim. Find its outer digit once on the published sole.
        TOptional<V> OuterDigit;
        if(PrintSide!=0.&&Player.Hide&&Player.Hide->IsVisible()&&Player.Hide->Bounds.GetBox().ExpandBy(R).IsInsideOrOn(Root)) {
            const auto* SkinRows=Scans.Find(Player.Anatomy);
            const auto* PadMesh=Player.Hide->GetProcMeshSection(0);
            if(SkinRows&&!SkinRows->IsEmpty()&&PadMesh&&PadMesh->ProcVertexBuffer.Num()==(*SkinRows)[0].P.Num()) {
                const auto& PadFrame=Player.Hide->GetComponentTransform();
                const V Out=Right*PrintSide;
                const V LocalOut=PadFrame.InverseTransformVectorNoScale(Out);
                V FarToe=PadFrame.InverseTransformPosition(NearPaw.Ankle);
                for(int Id:(*SkinRows)[0].Soles[NearFore]) {
                    const V TipPoint=PadMesh->ProcVertexBuffer[Id].Position;
                    if(((TipPoint-FarToe)|LocalOut)>0.) FarToe=TipPoint;
                }
                const V Finger=PadFrame.TransformPosition(FarToe);
                if(((Finger-NearPaw.Ankle)|Out)>.04*R) OuterDigit=Finger;
            }
        }
        // A withdrawing fist can be clear above a coach while the
        // attached leg pulls below its roof. The cut centre is shared
        // by the four skin sections and follows the deformed limb.
        // Tear clears Torn as soon as the last attachment gives way.
        const bool TrackWrist=Tracking&&LockedWrist;
        // A post can pass outside the last chest sample and across
        // a bent leg. Use the widest surviving hinge of this pose.
        constexpr double ChestEdge=.74;
        TOptional<V> HingeFocus;
        if(TrackWrist&&Player.UsesPads()&&Rival.ShoulderOpen()>0.) {
            double SpanY=ChestEdge*R;
            for(int Leg=0;Leg<4;++Leg) if(!(Player.Severed&(1<<Leg))) {
                const auto& Pad=Strand.Paws[Leg];
                const double Width=FMath::Abs((Pad.Hinge-Root)|Right);
                if(Width>SpanY&&Pad.Hinge!=Pad.Ankle&&V::DistSquared(Pad.Hinge,Root)<FMath::Square(2.*R)) {
                    SpanY=Width;
                    HingeFocus=Pad.Hinge;
                }
            }
        }
        if(CoverRun&&Tracking) SplitCentre=CutFocus;
        if(CoverRun&&Tracking&&Targeting()&&!Held&&!WatchingScout()&&Rival.Body&&Rival.Flexor.Active&&Player.UsesPads()) {
            double EdgeSpan=.74*R;
            for(int Leg=0;Leg<4;++Leg) if(!(Player.Severed&(1<<Leg))) {
                const V Joint=Strand.Paws[Leg].Hinge;
                const double AcrossJoint=FMath::Abs((Joint-Root)|Right);
                if(AcrossJoint>EdgeSpan&&V::DistSquared(Joint,Root)<FMath::Square(2.*R)) {
                    EdgeSpan=AcrossJoint;
                    KneeFocus=Joint;
                    KneeLeg=Leg;
                }
            }
        }
        // When the elevated boom retracts, clear sight through the
        // street can still leave the rival above the image. Compare
        // the two projected cores from each reachable eye. Spend the
        // same vertical reserve used for the player's centre.
        const bool FollowPair=PitchFollow&&Targeting()&&!Held;
        const V OtherCore=FollowPair?TrackedPosition():V::ZeroVector;
        auto RivalCrop=[&](V At,bool Rims,double* Guide=nullptr) {
            const Rot Look=FitLens(At);
            const V Near=Look.UnrotateVector(Root-At);
            const V Far=Look.UnrotateVector(OtherCore-At);
            if(Guide&&Far.X>0.) {
                const double Slope=CentreWidth(Near)/StreetLens::Aspect;
                *Guide=FMath::Max3(.0,FMath::Abs(Far.Z)-Slope*Far.X,FMath::Abs(Near.Z)-Slope*Near.X)/R;
            }
            const double Height=Aperture(Near)/StreetLens::Aspect;
            if(Rims) {
                // The centres can fit while the upper and lower edges
                // cut both cores. Price the worse cut once, in the same
                // projected units as a lost centre. A sphere's support
                // along the gate normal (Height,0,+/-1) scales with it.
                const double Scale=FMath::Sqrt(1.+Height*Height);
                const auto& Foe=WatchingScout()?Scout:Rival;
                return FMath::Max3(.0,FMath::Abs(Near.Z)+R*Scale-Near.X*Height,
                    FMath::Abs(Far.Z)+Foe.Radius()*Scale-Far.X*Height);
            }
            return FMath::Max(.0,FMath::Abs(Far.Z)-Far.X*Height);
        };
        // Extending a shortened boom can recover both cores. During
        // a turn the rival may stay outside even at full extension.
        // Let the lock finish turning instead of chasing it upwards.
        const V BoomRay=PriorEye-Root;
        const bool FramePair=FollowPair&&FMath::Abs(FMath::FindDeltaAngleDegrees(Framing.Yaw,View.Yaw))<=.001&&
            BoomRay.SizeSquared()<Back*Back&&RivalCrop(Root+BoomRay.GetSafeNormal()*Back,false)==0.;
        const bool FrameRims=FramePair&&!LockedWrist&&!HoldingWrist&&!Separating;
        constexpr double StrideHeight=1.53;
        auto LensMask=[&](V At,double* Crop=nullptr) {
            double LensPenalty=0.;
            if(FollowPair) {
                const double Loss=RivalCrop(At,FrameRims&&Crop,&LensPenalty);
                if(Crop&&FramePair) *Crop=Loss;
            }
            // A clear centre can still crop the outer shoulder or put
            // the blow directly behind the player. Score the actual
            // swept eye with its fitted yaw and current aperture.
            if(OpenFight&&(BoxedPair||FightShoulder!=0.f)) {
                const V Mark=Rival.Pos();
                const Rot Look=FitLens(At);
                const V Far=Look.UnrotateVector(Mark-At);
                const V Near=Look.UnrotateVector(Root-At);
                const double Width=Aperture(Near);
                const double Cut=FMath::Abs(Far.Y)+Rival.Radius()*FMath::Sqrt(1.+Width*Width)-Width*Far.X;
                // Against a wall the fitted yaw can lag the lock for a
                // whole turn. Check the planted stride at that yaw even
                // before the boom starts to rise. Preserve the far rim too.
                if(BoxedPair) {
                    const double Height=FrameGate(Near)/StreetLens::Aspect;
                    const double Scale=FMath::Sqrt(1.+Height*Height);
                    const double PairOverflow=Tune.CameraPair*FMath::Max3(FMath::Max(.0,Cut),
                        FMath::Abs(Near.Z)+StrideHeight*R*Scale-Near.X*Height,
                        FMath::Abs(Far.Z)+Rival.Radius()*Scale-Far.X*Height);
                    if(Crop) *Crop=FMath::Max(*Crop,PairOverflow);
                    else LensPenalty+=PairOverflow/R;
                }
                // Seeing both centres isn't enough when the hand is
                // buried in the far chest. Charge the overlap of their
                // silhouettes along the actual, swept line of sight.
                const double ProfileLoss=FMath::Max(.0,.94-FMath::Abs(StreetLens::ProfileView(At,Root,Mark)));
                const double Hidden=R-StreetLens::CastGap(At,Root,Pivot,Mark).Size();
                LensPenalty+=Tune.CameraPair*(FMath::Max3(.0,Cut,Hidden)/R+
                    2.5*FMath::Abs(FightShoulder)*ProfileLoss);
            }
            if(AcrossArm) {
                for(V Joint:{NearPaw.Hinge,NearPaw.Ankle}) {
                    if(!World->LineTraceTestByChannel(At,Joint,ECC_Visibility,Query)) {
                        // A grazing upright can hide the loaded edge while
                        // exposing the pivot. Reserve the inner third of the
                        // existing outline. Grade only a blocked rim, so a
                        // short swept step still makes progress at high Hz.
                        if(PrintSide!=0.&&Joint==NearPaw.Ankle) {
                            for(int Band=4;Band>0;--Band) {
                                const V Rim=Joint+Right*(PrintSide*R*.01*Band);
                                if(!World->LineTraceTestByChannel(At,Rim,ECC_Visibility,Query)) break;
                                LensPenalty+=.03;
                            }
                            FHitResult Upright;
                            if(OuterDigit.IsSet()&&World->LineTraceSingleByChannel(Upright,At,OuterDigit.GetValue(),ECC_Visibility,Query)&&
                               (Upright.GetComponent()!=Player.Pads[NearFore].Support.Get()||Upright.Item!=Player.Pads[NearFore].Instance)) {
                                // Price the blocked rim and the covered share of
                                // the print. A short pan can reveal part of it.
                                double Seen=0.,Hidden=1.;
                                // At high frame rates the projected step at the toe can
                                // be smaller than a sixteenth of the width of the paw.
                                for(int Split=0;Split<8;++Split) {
                                    const double Mid=.5*(Seen+Hidden);
                                    if(World->LineTraceTestByChannel(At,FMath::Lerp(Joint,OuterDigit.GetValue(),Mid),ECC_Visibility,Query))
                                        Hidden=Mid;
                                    else Seen=Mid;
                                }
                                LensPenalty+=.12+.3*(1.-Seen);
                            }
                        }
                        continue;
                    }
                    LensPenalty+=.3;
                    for(double Side:{-1.,1.})
                        if(World->LineTraceTestByChannel(At,Joint+Right*(.12*Side*R),ECC_Visibility,Query))
                            LensPenalty+=.12;
                }
            }
            for(const auto& Limb:NearBodies) {
                const double Gap=FMath::PointDistToSegment(At,Limb.A,Limb.B);
                // Leave a little room for the cloth outside the rigid
                // limb. Prefer a step that clears the whole capsule.
                const double Near=FMath::Max(.0,1.24-Gap/Limb.LimbRange);
                LensPenalty=FMath::Max(LensPenalty,Near+4.*FMath::Max(.0,1.-Gap/Limb.LimbRange));
            }
            // The fist can remain out after the guard plate breaks.
            // Keep the near corners clear for the live arm, then let
            // a receding panel leave the settled camera alone.
            if(TrackWrist) {
                FCollisionQueryParams Sight=Query;
                Sight.AddIgnoredComponent(Rival.Body);
                // A post can pass between the corner samples. Follow
                // the live hand through the same bounded steps. Give a
                // reachable blow room above the player's shoulder too.
                const double Exposed=Rival.ShoulderOpen();
                const V Knuckle=Rival.Flexor.At(1.);
                if(Exposed>0.) {
                    if(World->LineTraceTestByChannel(At,Knuckle,ECC_Visibility,Sight)) LensPenalty+=.53*Exposed;
                    else if(ReleasePoint.IsSet()||HingeFocus.IsSet()) {
                        // A clear cut is useful only alongside the attacker.
                        // Never trade the live fist for the lower rim.
                        const Rot Look=FitLens(At);
                        auto OutOfView=[&](V Mark) {
                            const V Local=Look.UnrotateVector(Mark-At);
                            return FMath::Abs(Local.Y)>.733*Local.X||FMath::Abs(Local.Z)>.398*Local.X;
                        };
                        const bool LostAttacker=OutOfView(Knuckle)||OutOfView(Rival.Pos())||
                            World->LineTraceTestByChannel(At,Rival.Pos(),ECC_Visibility,Sight);
                        if(ReleasePoint.IsSet()) {
                            FCollisionQueryParams CutSight=Sight;
                            if(auto* Piece=Player.Torn.Get()) CutSight.AddIgnoredComponent(Piece);
                            // A narrow post can pass between the two
                            // endpoints even while both remain visible.
                            if(LostAttacker||OutOfView(*ReleasePoint)||
                               World->LineTraceTestByChannel(At,*ReleasePoint,ECC_Visibility,CutSight)||
                               World->LineTraceTestByChannel(At,(*ReleasePoint+Knuckle)*.5,ECC_Visibility,CutSight))
                                LensPenalty+=.265*Exposed;
                        }
                        // Charge one limb rim. Revealing it gains nothing
                        // if the opposing fist or its owner leaves the shot.
                        if(HingeFocus.IsSet()&&(LostAttacker||OutOfView(*HingeFocus)||
                           World->LineTraceTestByChannel(At,*HingeFocus,ECC_Visibility,Sight)))
                            LensPenalty+=.12*Exposed;
                    }
                    if(ThreateningWrist) LensPenalty+=Exposed*
                        FMath::Max(.0,.96-FMath::PointDistToSegment(Pivot,At,Knuckle)/R);
                }
                return NearMask(At,Sight,LensPenalty);
            }
            return ScreenRisk?NearMask(At,Query,LensPenalty):LensPenalty;
        };
        // A post beside the boom can hide the striking arm or the
        // shield. Score the actual swept eye, not the desired orbit.
        // Splitting the plate removes Held before the transmitted
        // load leaves the hand. Follow the actual returning wrist
        // through the same swept steps while the palm is still open.
        const bool BracedReturn=!Held&&GripRecoil>0.f&&Targeting()&&WallView<=0.&&
            Player.Flexor.Active&&Player.Flexor.Palm>0.;
        const V ReturningPalm=BracedReturn?Player.Flexor.At(1.):Root;
        const bool HandPan=Held&&!Targeting()&&!Passing&&!Departing&&!Recoiling;
        // A low shelf can cover the grip or the bottom corner while
        // the centre ray stays clear. Keep the same rim through the pan.
        FGripSight GripSight;
        TOptional<V> DrawPatch,DrawBase;
        if(Tracking&&HandPan&&WallView<=0.&&ThrowTime<=0.f&&GripAge>=PalmCloseSeconds&&CameraLoad()==Held) {
            const V Patch=Held->GetComponentTransform().TransformPosition(GripPatch);
            const V Along=Framing.UnrotateVector(Patch-Root);
            if(Along.X>FMath::Abs(Along.Y)) {
                DrawPatch=Patch;
                RimAt(Held,Reachable,&DrawBase);
                if(Held->Bounds.SphereRadius<R&&Player.Tendon&&Player.Tendon->IsVisible())
                    GripSight.Read(*Player.Tendon,Held->Bounds.Origin,Reachable,Right);
            }
        }
        auto GuardMask=[&](V At,bool* BothHidden=nullptr) {
            if(DrawPatch.IsSet()) {
                // The wrist can stay behind the load itself, even from
                // a clear shoulder. Keep an independent view of the
                // weight it supports, from the grip down to the rim.
                const V Centre=Held->Bounds.Origin;
                const bool Hidden=World->LineTraceTestByChannel(At,*DrawPatch,ECC_Camera,Query)||
                    (DrawBase.IsSet()&&World->LineTraceTestByChannel(At,*DrawBase,ECC_Camera,Query))||
                    World->LineTraceTestByChannel(At,Centre,ECC_Visibility,Query);
                const double Reach=StreetLens::CastLoss(At,Root,Pivot,*DrawPatch,R);
                const double Bulk=StreetLens::CastLoss(At,Root,Pivot,Centre,R);
                const double Low=DrawBase.IsSet()?StreetLens::CastLoss(At,Root,Pivot,*DrawBase,R):Bulk;
                return (Hidden?.53:0.)+(Reach+.5*(Bulk+Low))/R+GripSight.Loss(At,R);
            }
            if(!Guarding&&!BracedReturn) return 0.;
            const auto& Foe=WatchingScout()?Scout:Rival;
            FCollisionQueryParams Sight=Query;
            Sight.AddIgnoredComponent(Foe.Body);
            // The camera ignores the carrier for sweeps. The carrier
            // can still hide the slab and the loaded wrist from view.
            // Use a continuous cost so small moves toward either open
            // flank count even before the whole grip is visible.
            const V Shoulder=StreetLens::Shoulder(Root,R);
            auto CoveredByBody=[&](V Aim) {
                const double Gap=FMath::PointDistToSegment(Shoulder,At,Aim);
                return FMath::Max(.0,.96-Gap/R);
            };
            if(BracedReturn) {
                const bool Hidden=World->LineTraceTestByChannel(At,ReturningPalm,ECC_Camera,Sight);
                double BodyLoss=CoveredByBody(ReturningPalm);
                if(HoldingWrist&&BodyLoss>0.&&V::DistSquared(Shoulder,ReturningPalm)>FMath::Square(.96*R)) {
                    // Travel is priced at the eye. A screen near the hand
                    // moves by only its fraction of the eye step. Use the
                    // prior ray for every candidate, and only while a
                    // tangent outside the shoulder can actually exist.
                    const V Near=FMath::ClosestPointOnSegment(Shoulder,PriorEye,ReturningPalm);
                    const double ArmEnd=V::Distance(Near,ReturningPalm);
                    if(ArmEnd>UE_SMALL_NUMBER&&V::DistSquared(Near,Shoulder)<FMath::Square(.96*R))
                        BodyLoss*=V::Distance(PriorEye,ReturningPalm)/ArmEnd;
                }
                return Player.Flexor.Palm*(BodyLoss+(Hidden?.53:0.));
            }
            const V OpponentAt=TrackedPosition(),Sleeve=Right*(Foe.Radius()*.75);
            // Signed separation keeps the pan moving toward the clear
            // lane even when the first few steps cross the carrier.
            const double Arm=V::Dist2D(GuardHand,Shoulder);
            const double AcrossGrip=((At-Shoulder)|GuardSide)*Arm/FMath::Max(R,V::Dist2D(At,GuardHand));
            double Block=GuardSide.IsZero()?0.:FMath::Max(.0,.90-AcrossGrip/R)*2.*Profile;
            for(V Aim:{GuardHand,Held->Bounds.Origin}) Block+=CoveredByBody(Aim);
            // The hand can brace the outer edge while a narrow post
            // leaves the centre visible. Count the shield only once.
            if(World->LineTraceTestByChannel(At,Held->Bounds.Origin,ECC_Camera,Sight)||
               (!GuardHand.Equals(Held->Bounds.Origin,.01)&&World->LineTraceTestByChannel(At,GuardHand,ECC_Camera,Sight)))
                Block+=2.;
            int HiddenShoulders=0;
            for(V Aim:{OpponentAt+Sleeve,OpponentAt-Sleeve})
                if(World->LineTraceTestByChannel(At,Aim,ECC_Camera,Sight)) ++HiddenShoulders;
            Block+=2.*HiddenShoulders;
            // Break a tie on a partly visible shoulder line by
            // keeping the torso clear along with the near shoulder.
            if(HiddenShoulders>0&&World->LineTraceTestByChannel(At,OpponentAt,ECC_Camera,Sight))
                Block+=2.;
            if(BothHidden) *BothHidden=HiddenShoulders==2;
            return NearMask(At,Sight,Block);
        };
        // Keep the same physical corners through this local search.
        // An axis-aligned envelope invents corners as a load rolls.
        const auto Lip=RimAt(Tracking?Departing:nullptr,Reachable);
        // A low hit can clear the shoulder and still cross the wider
        // belly. Keep the clearance already won before the mouse turn.
        // If still occluded, follow the shoulder tangent out instead
        // of chasing the opposite side of the torso.
        const double CoreRoom=Recoiling?FMath::Min(R,FMath::PointDistToSegment(Root,Camera+Motion,ReleaseView.Contact)):0.;
        auto ReboundGap=[&](V At) {
            const V HitAt=ReleaseView.Contact;
            return FMath::Min3(StreetLens::CastGap(At,Root,Pivot,HitAt).Size()-.82*R,
                StreetLens::CastGap(At,Root,Pivot,Recoiling->Bounds.Origin).Size()-.82*R,
                FMath::PointDistToSegment(Root,At,HitAt)-CoreRoom);
        };
        bool ShortRebound=false,PanAcrossHit=false;
        // After a split the old rim is gone. Follow the surviving
        // piece and the point that took the blow through obstructions.
        if(Tracking&&Recoiling) {
            const V Next=PriorEye+(Reachable-PriorEye).GetClampedToMaxSize(MaxSlew);
            for(V Aim:{Recoiling->Bounds.Origin,ReleaseView.Contact}) {
                const auto Hit=Trace(Next,Aim,0.,Player.Body,Recoiling);
                if(Hit.bBlockingHit&&V::DistSquared(Hit.ImpactPoint,Aim)>1.) {
                    Departing=Recoiling;
                    break;
                }
            }
            // The player is ignored by both street rays. A mouse turn
            // can still sweep the shoulder across the struck corner
            // before the boom reaches its open tangent.
            const double BeforePan=FMath::PointDistToSegment(Pivot,Camera+Motion,ReleaseView.Contact);
            PanAcrossHit=FMath::PointDistToSegment(Pivot,PriorEye,ReleaseView.Contact)+.01<FMath::Min(.82*R,BeforePan);
            if(PanAcrossHit) Departing=Recoiling;
            // Even a full-length boom can cross the back while
            // returning to the shoulder. Test the next swept step,
            // not just the clear destination on the opposite side.
            ShortRebound=!Departing&&(Restricted||ReboundGap(Next)<0.);
        }
        // Only defer recovery of a stride the boom has already lost.
        // On open ground keep the full margin through the turn.
        // A rack can leave less space than a full stride. Allow
        // the eye to spend that reserve during flight as well as
        // rebound while retaining the actual pose and swept path.
        // A shelf can also cross just the rim without masking the
        // centre. Spend the same reserve along a restricted flight.
        const bool TightFlight=Restricted&&Departing&&!CastTouch&&Departing==LaunchedDebris.Get();
        const V BeforeStep=Framing.UnrotateVector(Root-PriorEye);
        const bool SpentMargin=FMath::Abs(BeforeStep.Y)+1.55*R>.733*BeforeStep.X||
            FMath::Abs(BeforeStep.Z)+1.53*R>.41*BeforeStep.X;
        const bool RecoverStride=ShortRebound&&BeforeStep.X<Back&&SpentMargin;
        auto LowRay=[&](V At,UPrimitiveComponent* CarriedObject) {
            const V Subject=Framing.UnrotateVector(Root-At);
            const double Fov=StreetLens::OrbitFOV(Subject,R);
            const double Quarter=.5*FMath::Tan(FMath::DegreesToRadians(.5*Fov))/StreetLens::Aspect;
            const V Near=At+Framing.RotateVector(V(1.,0.,-Quarter))*FMath::Min(3.*R,.48*Subject.Size());
            return Trace(At,Near,0.,Player.Body,CarriedObject);
        };
        auto HitMask=[&](V At) {
            if(ShortRebound) {
                // Prefer a clear shot to regaining one step of boom.
                // Until a clear step exists, keep closing the gap.
                const double Hidden=-ReboundGap(At);
                // Fade the correction, not the value of one legal step.
                // Otherwise the return pan can buy a blocked sightline
                // while both the case and the impact are still in view.
                return Hidden>0.?(MaxSlew+ReleaseView.Rebound(Time)*4.*Hidden)/R:0.;
            }
            if(!Departing) return 0.;
            auto Block=[&](V Point,V Base) {
                const auto ScreenHit=Trace(At,Point,0.,Player.Body,Departing);
                // Parallax at the far end of this ray is small. A lip
                // actually touching the load should not whip the eye.
                const double Wall=ScreenHit.bBlockingHit?FMath::SmoothStep(.0,R,V::Dist(ScreenHit.ImpactPoint,Point)):.0;
                const double Shoulder=StreetLens::CastLoss(At,Base,Pivot,Point,R)/R;
                // After a split the falling stock and the shoulder can
                // cover the same ray independently. Keep the corner
                // clear of the body while the stock crosses it.
                return Recoiling?Wall+Shoulder:FMath::Max(Wall,Shoulder);
            };
            // The centre and the loaded corner must both clear the
            // ribs. A free edge can still show under the raised arm.
            double ParcelCost=2.*Block(Departing->Bounds.Origin,Root);
            // Share the centre penalty between the present load and
            // the first surface on its committed bearing.
            if(CastBearing.IsSet()) ParcelCost=FMath::Max(ParcelCost,2.*Block(*CastBearing,Root));
            if(Recoiling) {
                const double Belly=2.*(CoreRoom-FMath::PointDistToSegment(Root,At,ReleaseView.Contact))/R;
                return ReleaseView.Rebound(Time)*(ParcelCost+4.*FMath::Max(Block(ReleaseView.Contact,Root),Belly));
            }
            // A shortened boom can put the line to the flying mass
            // through the core while it clears the narrower shoulder.
            // Use the deeper obstruction once, keeping the rim and
            // the actual impact separate.
            if(Restricted&&Departing==LaunchedDebris.Get()) {
                const double CoreGap=FMath::PointDistToSegment(Root,At,Departing->Bounds.Origin);
                ParcelCost=FMath::Max(ParcelCost,4.*FMath::Max(.0,1.-CoreGap/R));
            }
            if(CastTouch) {
                // A low strike can take two steps to clear the ribs.
                // Expose the shoulder on the frame carrying the impulse.
                // After separation the falling case owns that space.
                const V Point=CastTouch->Hit.ImpactPoint;
                const double ShoulderGap=FMath::PointDistToSegment(Pivot,At,Point);
                // A corner can pass below the shoulder and behind the
                // wider belly even when the centre clears both.
                const double BellyGap=FMath::PointDistToSegment(Root,At,Point);
                ParcelCost+=4.*(Block(Point,Root)+2.*FMath::Max3(.0,.82-ShoulderGap/R,1.-BellyGap/R));
            }
            // A loose rim can clear the shoulder yet cross the belly.
            // Keep a clear view worth one pan step until the actual hit
            // takes over. A held case still has to show the carrying arm.
            const bool Flying=Departing==LaunchedDebris.Get()&&!CastTouch;
            for(const V& Point:Lip) {
                ParcelCost+=Block(Point,Flying?Root:Pivot);
                if(Flying&&StreetLens::CastGap(At,Root,Pivot,Point).Size()<.82*R)
                    ParcelCost+=MaxSlew/R;
            }
            // Recoil can carry the boom just above the kerb. The near
            // quarter of the image still needs clearance when the far
            // end of the load drops below shoulder height. If the
            // back already covers the actual impact, regain the
            // sightline before recovering the foreground.
            if(!ScreenedHit&&At.Z<Root.Z&&Framing.Pitch>=0.) {
                const auto Grade=LowRay(At,Departing);
                if(Grade.bBlockingHit&&Grade.ImpactNormal.Z>.5&&Grade.GetComponent()&&!Grade.GetComponent()->IsSimulatingPhysics())
                    ParcelCost+=1.-Grade.Time*Grade.Time;
            }
            return ParcelCost;
        };
        // A curb, shelf or prone shopper can fill the lower quarter
        // without touching the rays to the ribs. Look only through
        // the near half of the boom, leaving the floor at the feet.
        auto BlocksStance=[&](V At) {
            return At.Z<Root.Z&&Framing.Pitch>=0.&&LowRay(At,Held).bBlockingHit;
        };
        const bool OverBody=Tracking&&HandPan&&
            BlocksStance(PriorEye+(Reachable-PriorEye).GetClampedToMaxSize(MaxSlew));
        // A low shelf can already cross the belly while the centre
        // still clears it. Keep the same stride allowance on both sides
        // of that crossing. The measured pose still pays its full crop.
        const bool OverShelf=Tracking&&HandPan&&L!=-DBL_MAX&&
            (World->LineTraceTestByChannel(PriorEye,Root-Up*(.4*R),ECC_Visibility,Query)||
             World->LineTraceTestByChannel(Reachable,Root-Up*(.4*R),ECC_Visibility,Query));
        // A target already stopped against the next shelf can be
        // close to the carried eye but outside the centre guide.
        const V SubjectAtStop=Framing.UnrotateVector(Root-Reachable);
        const bool TurningSide=Restricted&&!AgainstBack&&!Passing&&!Targeting()&&!CameraLoad()&&Panels.IsEmpty();
        const bool OutsideSide=TurningSide&&FMath::Abs(SubjectAtStop.Y)>=.68*SubjectAtStop.X;
        // On a turn away from the core the eye can enter a gap
        // before the centre leaves the guide. Check the existing
        // stride reserve at the real eye as the turn meets a face.
        const V AtEye=Framing.UnrotateVector(Root-Camera);
        const bool TurningPast=Tracking&&TurningSide&&AtEye.X>R&&FMath::Abs(AtEye.Y)+1.55*R>.733*AtEye.X&&
            AtEye.Y*FMath::FindDeltaAngleDegrees(Lens.Yaw,Framing.Yaw)<0.&&
            (World->SweepTestByChannel(Camera,PriorEye,FQuat::Identity,ECC_Camera,Probe,Query)||
             World->SweepTestByChannel(Pivot,PriorEye,FQuat::Identity,ECC_Camera,Probe,Query));
        // Start searching before a turning boom takes the centre
        // behind a roof, while a short step can still clear it.
        // A long boom can be clear at both ends while the far side of
        // a corner fills the frame. Sweep from the subject so the first
        // plane always faces the street the body is actually standing in.
        FHitResult CityFace;
        const bool CityLane=Tracking&&City>0.&&!Targeting()&&!CameraLoad()&&WallView<=0.&&!Passing;
        // SlideEye can still return a distant destination. Check the
        // carried eye and the next affordable step along the same chord.
        const V NextEye=PriorEye+(Reachable-PriorEye).GetClampedToMaxSize(MaxSlew);
        const V NextPose=Framing.UnrotateVector(Root-NextEye);
        const V NowPose=Framing.UnrotateVector(Root-PriorEye);
        auto LaneRoom=[](V D){return .71*D.X-FMath::Abs(D.Y);};
        const V LanePose=LaneRoom(NowPose)<LaneRoom(NextPose)?NowPose:NextPose;
        const bool LosingFlank=CityLane&&LaneRoom(LanePose)<R;
        const bool CityBlocked=CityLane&&
            (World->SweepSingleByChannel(CityFace,Root,PriorEye,FQuat::Identity,ECC_Camera,Probe,Query)||
             LosingFlank||CityCorner||World->LineTraceTestByChannel(Reachable,Root,ECC_Visibility,Query));
        if(Tracking&&(OutsideSide||TurningPast||Passing||OverBody||OverShelf||!Panels.IsEmpty()||Reachable!=Target||V::DistSquared(PriorEye,Target)>MaxSlew*MaxSlew||
           LensMask(Reachable)>0.||GuardMask(Reachable)>0.||HitMask(Reachable)>0.||CityBlocked)) {
            const V Advance=(Target-PriorEye).GetClampedToMaxSize(MaxSlew);
            KneeSearch=true;
            double Error=DBL_MAX;
            double OutsideCost=DBL_MAX;
            double EdgeCost=DBL_MAX;
            V EdgeEye=PriorEye;
            bool CentreBlocked=false;
            int BestPass=0;
            // Move out of the vehicle lane while there is still room
            // ahead of the grille. A clear view on the next step can
            // lead straight under the bumper a few frames later.
            V ExitSide=V::ZeroVector;
            if(Passing) {
                const V Travel=Dir(Screen.GetComponent()->GetPhysicsLinearVelocity());
                const V Side=Up^Travel;
                ExitSide=Side*FMath::Sign(Side|(Pivot-NearFace));
            }
            const double CrossToSafety=(NearFace-PriorEye)|ExitSide;
            const bool SweptByCoach=Passing&&Panels.ContainsByPredicate([&](const FPanel& Panel) {
                return Panel.Surface==Screen.GetComponent()&&Panel.Moving&&
                    Panel.Box.ComputeSquaredDistanceToPoint(Panel.Future.InverseTransformPosition(PriorEye))
                        <=FMath::Square(Probe.GetSphereRadius());
            });
            const bool CrossingLane=CrossToSafety>R||SweptByCoach;
            const bool LosingSubject=L!=-DBL_MAX&&
                World->LineTraceTestByChannel(PriorEye,Root,ECC_Visibility,Query);
            // A falling edge can hide the shoulders before crossing the
            // middle ray. Do not recover extra stride room by lifting
            // that last clear ray into the same moving surface.
            const double UpperLine=Player.Hide&&Player.Hide->IsVisible()?
                FMath::Min(.8*R,.9*(Player.Hide->Bounds.GetBox().Max.Z-Root.Z)):0.;
            FHitResult ShoulderHit;
            // The folded upper edge can be at rest while the next
            // extension of the boom would put it across both shoulders.
            auto MasksCrest=[&](V At) {
                return UpperLine>.5*R&&World->LineTraceTestByChannel(At,Root+Up*UpperLine,ECC_Visibility,Query);
            };
            const bool CrestCovered=L!=-DBL_MAX&&(MasksCrest(PriorEye)||MasksCrest(Reachable));
            const bool UnderEdge=L!=-DBL_MAX&&!LosingSubject&&!Panels.IsEmpty()&&
                World->LineTraceSingleByChannel(ShoulderHit,PriorEye,Root+Up*(.5*R),ECC_Visibility,Query)&&
                Panels.ContainsByPredicate([&](const FPanel& P){return P.Moving&&P.Surface==ShoulderHit.GetComponent();});
            // The player can pan across a case during the wind-up.
            // Forecast the current pan only over the same short interval
            // used for moving panels. Never apply it to the actual aim.
            if(!Targeting()&&(Departing||Recoiling)) {
                const double Delta=FMath::FindDeltaAngleDegrees(Lens.Yaw,Framing.Yaw);
                TurnAhead=FMath::Clamp(Delta,-LockArc,LockArc)*PanelLead;
            }
            const FQuat LookAhead(Up,FMath::DegreesToRadians(TurnAhead));
            bool Cropped=false;
            // A clear destination for the boom can still pan a wire
            // across a loaded heel on the way there. Compare only
            // reachable steps, using the projected size of the pad at
            // the crossing. Discount heels behind the rump.
            auto HeelMask=[&](V At) {
                double Mask=0.;
                if(!BearingView||!Player.UsesPads()||Steel.IsEmpty()) return Mask;
                for(int i=2;i<4;++i) {
                    const auto& Paw=Strand.Paws[i];
                    if(!Paw.Seated||!Paw.Base.IsValid()||Paw.Reaction.IsNearlyZero()) continue;
                    const V Ray=Paw.Sole-At;
                    if((Ray|Paw.Normal)>=0.||Ray.SizeSquared()<R*R) continue;
                    const double Gap=FMath::PointDistToSegment(Root,At,Paw.Sole);
                    const double Weight=FMath::SmoothStep(.72,1.14,Gap/R)*
                        FMath::SmoothStep(.0,.28,Paw.Reaction.Size());
                    if(Weight<=0.) continue;
                    for(const auto& Bar:Steel) {
                        V Sight,Wire;
                        FMath::SegmentDistToSegmentSafe(At,Paw.Sole,Bar.Key,Bar.Value,Sight,Wire);
                        const double Along=((Sight-At)|Ray)/Ray.SizeSquared();
                        const double Width=R*.36*Along;
                        if(Width>0.) Mask=FMath::Max(Mask,Weight*(1.-FMath::SmoothStep(.0,Width,V::Distance(Sight,Wire))));
                    }
                }
                return Mask;
            };
            // If the lens was caught by a moving obstacle, the useful
            // choice may fit the core even when no eye fits every leg.
            // The real lens widens as the player slides to the edge.
            // A narrow fixed gate can reject every clear step around
            // the front corner and snap the eye to the near side.
            // The centre guide sits inside the widest free lens. A
            // falling edge can leave a clear lane between the guide
            // and the aperture. Use it only with a measured silhouette.
            const bool SkirtPanel=ScreenRisk&&L!=-DBL_MAX;
            // When the turn carries the ribs across the impact, use
            // only the aperture the eye already had. Spending extra
            // width from the new offset would drive the boom outward.
            const double RecoveryWidth=PanAcrossHit&&SpentMargin&&!Restricted&&!LosingSubject&&!Passing?
                FrameGate(BeforeStep):Half;
            const bool WideRecovery=RecoveryWidth>Half;
            auto HalfGate=[&](V D) {
                // Use the visible aperture while recovering from the
                // shoulder. The normal inset can be farther than one
                // step away even with the whole chord unobstructed.
                if(AgainstBack&&!Passing&&!Targeting()) return Aperture(D);
                return (Passing||Targeting()||SkirtPanel)?CentreWidth(D):.68;
            };
            auto InsideGate=[&](V D) {
                return FMath::Abs(D.Y)<HalfGate(D)*D.X&&FMath::Abs(D.Z)<CentreSlope*D.X;
            };
            bool RecoverCore=false,LostEye=false;
            bool HeelBlocked=false;
            // Near a traffic light the actor can pass from one side
            // of a narrow post to the other. The eye must clear it
            // but a few centimetres of boom overlap are preferable
            // to orbiting through the entire player in a single frame.
            FCollisionQueryParams Boom=Query;
            Boom.AddIgnoredComponent(LampMasts);
            // Once the aim is latched, the forearm can already hide
            // the load. Leave a new grip and ordinary carries alone.
            // On a short rebound the low corner can show under a fold
            // while the shoulder estimate sends the eye across the back.
            auto* CoverMesh=ShortRebound?Player.Hide:
                (Departing&&!Recoiling&&(!Held||Held==Departing)?Player.Tendon:nullptr);
            const auto* Sleeve=CoverMesh&&CoverMesh->IsVisible()?CoverMesh->GetProcMeshSection(0):nullptr;
            struct FSleeveLane { V Eye; double Cost,Mask; };
            TArray<FSleeveLane,TInlineAllocator<32>> SleeveLanes;
            V StepOrigin=PriorEye;
            auto ResolveStep=[&](V At,bool KeepClear=false) {
                FHitResult Hit;
                World->SweepSingleByChannel(Hit,Pivot,At,FQuat::Identity,ECC_Camera,Probe,Query);
                // Only cross the narrow support if pulling the eye
                // inside it would give up the room needed for the legs.
                if(Hit.GetComponent()==LampMasts&&Hit.Distance<Radius)
                    World->SweepSingleByChannel(Hit,Pivot,At,FQuat::Identity,ECC_Camera,Probe,Boom);
                // The whole camera needs room at the eye. Between
                // the shoulder and the lens a grazing rail can block
                // the full probe while the sight line remains clear.
                // Keep the eye on this side when there is a clear path
                // at the near clip radius and space for the lens.
                if(Hit.bBlockingHit) {
                    const auto Sight=FCollisionShape::MakeSphere(StreetLens::SightRadius(R));
                    FHitResult Glance;
                    // Try another attachment on the player's own
                    // collision sphere as the shoulder moves below
                    // a projecting grate. The eye path below still
                    // requires the full lens clearance.
                    for(const V& Off:{Pivot-Root,V::ZeroVector,Up*R*.85,-Up*R*.49,Right*R*.61,-Right*R*.61}) {
                        if(World->SweepSingleByChannel(Glance,Root+Off,At,FQuat::Identity,ECC_Camera,Sight,Query)) continue;
                        Hit=FHitResult();
                        break;
                    }
                }
                // The coach can occupy the outgoing boom. Keep sliding
                // the unobstructed eye chord, even if the body ray is
                // still partially covered at this intermediate step.
                // The lock can aim well past a coach even when only
                // the previous boom crosses it. Keep the same swept
                // eye and visibility cost during that part of the pan.
                // A moving sheet can cross every shoulder ray in one
                // frame. Keep the swept eye on its side of the sheet
                // and let the existing mask cost steer around the rim.
                const bool Veiled=LosingSubject&&Hit.bBlockingHit&&Panels.ContainsByPredicate([&](const FPanel& P){
                    return P.Moving&&P.Surface==Hit.GetComponent();
                });
                const bool Crossing=Veiled||(Passing&&Hit.GetComponent()==Screen.GetComponent())||
                    (Targeting()&&Hit.bBlockingHit&&Coachwork.Contains(Hit.GetComponent())&&
                     PriorEye.Z-Probe.GetSphereRadius()>Hit.GetComponent()->Bounds.GetBox().Max.Z);
                const V End=Hit.bBlockingHit&&!Crossing?Hit.Location:At;
                const V Clear=End==Target?Reachable:SlideEye(End);
                // The boom can shorten by metres after a bounded step.
                // Limit the resolved eye whenever a clear step exists.
                if(!LostEye&&V::DistSquared(Clear,StepOrigin)>FMath::Square(MaxSlew+.01)) return;
                if(World->OverlapBlockingTestByChannel(Clear,FQuat::Identity,ECC_Camera,Probe,Query)) return;
                const V D=Framing.UnrotateVector(Root-Clear);
                if(D.X<=R||V::Dist(Pivot,Clear)<1.46*R||D.Size()<1.46*R) return;
                // Reject a veiled step outside the frame before it
                // can displace an in-frame step and force a camera cut.
                if((RecoverCore||Passing||Veiled)&&!InsideGate(D)) return;
                const bool ThrowSight=WideRecovery||((Departing||ShortRebound)&&Restricted&&!LosingSubject&&!Passing);
                const double Gate=L!=-DBL_MAX||ThrowSight||OverBody?FrameGate(D):Half;
                const double Crop=L!=-DBL_MAX?FrameLoss(LensToWorld.UnrotateVector(Clear-Start),D,Gate,
                    SkirtPanel?HalfGate(D):.68):0.;
                // The pose is from the last skin update. Leave room
                // for the next stride even when the feet are together.
                // A rack can shorten the boom during a throw. Reserve
                // the same stride in the opened lens that fits the skin.
                const double StrideGate=WideRecovery?FMath::Min(Gate,RecoveryWidth):Gate;
                const double SideGate=ThrowSight?FMath::Max(.733,StrideGate):.733;
                // A step along the opened gate preserves the near rim.
                // Charging stride at the narrow angle can reverse that
                // step as soon as both centres clear the awning.
                const double TopGate=ThrowSight||OverBody||FrameRims?FMath::Max(.41,FrameHeight((StrideGate-Half)/(Wide-Half))):.41;
                const double Clip=FMath::Max(Crop,FMath::Max(.0,FMath::Abs(D.Y)+1.55*R-SideGate*D.X)
                    +FMath::Max(.0,FMath::Abs(D.Z)+StrideHeight*R-TopGate*D.X));
                // Seeing a hip around a pole may still leave the
                // centre of the animal hidden. Prefer a shorter step
                // with a sightline to the middle of the shoulders.
                // Sample the projected width of the chest. A wire
                // crossing the centre is a small loss of coverage,
                // never a reason to cut to the other side of a post.
                const V Chest=Root+Up*(.5*R);
                const bool Obstructed=World->LineTraceTestByChannel(Clear,Chest,ECC_Camera,Query);
                double PairLoss=0.;
                double Masked=(Obstructed?5.5:0.)+4.*LensMask(Clear,&PairLoss);
                if(Departing||ShortRebound) {
                    // A shot through a gap must not buy a jump past the
                    // pan limit. Longer emergency steps keep their old rank.
                    Masked+=HitMask(V::DistSquared(Clear,PriorEye)<=FMath::Square(MaxSlew+.01)?Clear:Reachable);
                }
                // A vertical pole covers three torso samples at once.
                // Keep a readable strike ahead of a clear outer flank.
                // At high refresh rates one step can stay completely
                // behind the post. Compare where that pan would lead.
                bool BothHidden=false;
                const double CoveredGrip=GuardMask(Clear,&BothHidden);
                if(Guarding&&Dt<.14&&!BothHidden&&!Motion.IsNearlyZero()) {
                    const auto& Foe=WatchingScout()?Scout:Rival;
                    FCollisionQueryParams Sight=Query;
                    Sight.AddIgnoredComponent(Foe.Body);
                    // The lock carries the camera with the player. A clear
                    // lane now can cross a tall roof in the next stride.
                    const V Drift=(Clear-Camera)*(.14/Dt-1.);
                    const V Next=TrackedPosition()+Foe.Body->GetPhysicsLinearVelocity()*(.14-Dt);
                    if(World->LineTraceTestByChannel(Clear+Drift,Next,ECC_Camera,Sight))
                        Masked+=FMath::Min(1.,Motion.Size()*.14/(Dt*R));
                }
                if(CoveredGrip>0.) {
                    const V Pan=(Clear-PriorEye).GetClampedToMaxSize(MaxSlew);
                    // Across a wide obstacle both shoulders can stay
                    // hidden for several steps. Price the continuation
                    // over the same interval as a covered torso.
                    const double Horizon=BothHidden?.14:.05;
                    const V Beyond=SlideEye(Clear+Pan*FMath::Max(.0,Horizon/Dt-1.));
                    Masked+=4.*CoveredGrip+FMath::Min(CoveredGrip,GuardMask(Beyond));
                }
                for(double Side:{-ChestEdge,-.37,.37,ChestEdge})
                    if(World->LineTraceTestByChannel(Clear,Chest+Right*(Side*R),ECC_Camera,Query))
                        Masked+=1.75;
                // Use the rendered back to measure the gap above the
                // chest. A fold can hide both shoulders without reaching
                // the half-height row. Keep the existing low rays too.
                if(UpperLine>.5*R) for(double Side:{-.37,.0,.37})
                    if(World->LineTraceTestByChannel(Clear,Root+Up*UpperLine+Right*(Side*R),ECC_Visibility,Query))
                        Masked+=1.75;
                // Fixed lintels and canvas can obscure the torso just
                // as a falling panel can. Measure them even when the
                // only moving object in this street is the player.
                // The desired lane may be clear even when a sideways
                // step taken to expose the grip dips behind the curb.
                double Foreground=HandPan&&BlocksStance(Clear)?1.:0.;
                for(double Level:{-.4,.0,.4}) for(double Side:{-.55,.0,.55})
                    if(World->LineTraceTestByChannel(Clear,Root+(Up*Level+Right*Side)*R,ECC_Visibility,Query))
                        Foreground+=1.;
                Masked+=2.6*Foreground;
                // When a falling panel fills the whole reachable arc,
                // all current views can hide the same points. Prefer a
                // step whose continuation sees past the edge. The eye
                // itself stays on the swept chord for this tick.
                if(Foreground>=3.) {
                    const V Pan=Clear-PriorEye;
                    const V Beyond=SlideEye(Clear+Pan.GetClampedToMaxSize(MaxSlew)*FMath::Min(4.,.14/Dt));
                    for(double Level:{-.4,.0,.4})
                        if(World->LineTraceTestByChannel(Beyond,Root+Up*(Level*R),ECC_Visibility,Query))
                            Masked+=.72;
                }
                if(!Panels.IsEmpty()) {
                    double Risk=0.;
                    TOptional<V> Continued;
                    for(const auto& Panel:Panels) {
                        const V Eye=Panel.Future.InverseTransformPosition(Clear);
                        const V Centre=Panel.Future.InverseTransformPosition(Root);
                        double Covered=0.;
                        // A broad sheet can cross an entire shoulder
                        // before a ray through the spine registers it.
                        const bool WideSheet=Panel.Moving&&(Foreground>=2.||UnderEdge||Panel.Box.GetExtent().GetMax()>=R);
                        for(double Level:{-.42,.0,.42}) for(double Side:{-.55,.0,.55}) {
                            if(!WideSheet&&Side!=0.) continue;
                            const V AtBody=Centre+Panel.Future.InverseTransformVectorNoScale((Up*Level+Right*Side)*R);
                            const bool Still=FMath::LineBoxIntersection(Panel.Box,Eye,AtBody,AtBody-Eye);
                            if(!Still&&!WideSheet) continue;
                            Covered+=Still?1.:0.;
                            // A moving edge may cover every single-step eye
                            // by the time it arrives. Share the forecast
                            // between stopping here and continuing the pan
                            // over the same interval on a swept chord.
                            if(Panel.Moving) {
                                if(!Continued.IsSet())
                                    Continued=SlideEye(Clear+(Clear-PriorEye).GetClampedToMaxSize(MaxSlew)*PanelLead);
                                const V Beyond=Panel.Future.InverseTransformPosition(Continued.GetValue());
                                const bool Swept=FMath::LineBoxIntersection(Panel.Box,Beyond,AtBody,AtBody-Beyond);
                                Covered+=.5*(int(Swept)-int(Still));
                            }
                        }
                        Risk=FMath::Max(Risk,WideSheet?Covered/3.:Covered);
                    }
                    Masked+=2.1*Risk;
                }
                // The old shoulder offset turns with the lens too. If
                // that arc ends behind a wall, steer toward a clear
                // shoulder while the player is still in view. Keep the
                // actual eye on the collision-tested chord this frame.
                double LostArc=0.;
                if(TurnAhead!=0.) {
                    const V Next=Pivot+LookAhead.RotateVector(Clear-Pivot);
                    LostArc=V::Distance(Next,Sweep(Next));
                }
                const double Heel=HeelMask(Clear);
                // The stride envelope is a reserve. Once the actual
                // pose fits, spending it to see past a moving screen is
                // preferable to keeping the whole player behind cloth.
                // The camera can fit the shoulders and still run a low
                // strike through the belly. Keep the actual pose in
                // frame and use spare stride room to clear the contact.
                const bool SpendStride=LosingSubject||OverShelf||ShortRebound||TightFlight||
                    ((UnderEdge||CrestCovered||SkirtPanel||Separating||(CityBlocked&&L!=-DBL_MAX))&&Crop<=0.);
                // The first rebound already charges a full step for
                // losing the hit. Spare stride room cannot buy it back.
                const double Allowance=RecoverStride||TightFlight?MaxSlew:2.6*R;
                const double Reserve=SpendStride?FMath::Min(40.*Clip,40.*Crop+Allowance):40.*Clip;
                // The coach can spend the stride reserve, but trimming
                // the live pose to get closer to the bumper hides landing.
                const double CropCost=Passing?40.*FMath::Max(CrossingLane?0.:Crop,
                    FMath::Max(.0,FMath::Abs(D.Y)-(HalfGate(D)-.03)*D.X)+
                    FMath::Max(.0,FMath::Abs(D.Z)-.37*D.X))+.65*Clip:Reserve;
                // Until the boom clears the nose, closing straight along
                // the obscured ray keeps the player hidden. Approach
                // the outer tangent, then come in along the near side.
                const bool Screened=Passing&&World->LineTraceTestByChannel(Clear,Root,ECC_Visibility,Query);
                const double Nose=Screened&&Foreground>0.?9.*FMath::Max(.0,.73*D.X-FMath::Abs(D.Y)):0.;
                // A lateral run can drag the player to the screen edge
                // while every ray to the body is clear. Recover the near
                // shoulder before the wall closes the return path.
                const double FlankLoss=LosingFlank?FMath::Max(.0,R-LaneRoom(D)):0.;
                // The desired boom can already be braking while a
                // full-body fit keeps sending the eye over the roof.
                // Price the excess on the reachable step as well.
                const double Overrun=CityCorner?FMath::Max(.0,V::Dist(Clear,Pivot)-CornerRoom):0.;
                const double Cost=Nose+64.*FlankLoss+80.*Overrun+V::Distance(Clear,Target)*((Passing||PassShoulder)?8.:1.)+1.65*Heel*R+3.*LostArc+
                    14.*FMath::Max(.0,V::Distance(Clear,PriorEye)-MaxSlew)+CropCost+40.*PairLoss+Masked*R*(Passing?.17:1.);
                if(KeepClear&&(Masked>0.||Clip>0.||V::Distance(Clear,PriorEye)>MaxSlew+.01)) return;
                if(KneeOnly) {
                    if(!Obstructed&&Foreground==0.&&Clip==0.&&V::Distance(Clear,PriorEye)<=MaxSlew+.01&&
                       InsideGate(FitLens(Clear).UnrotateVector(Root-Clear))&&
                       !KneeLanes.ContainsByPredicate([&](const auto& Old){return Old.Eye.Equals(Clear,.01);}))
                        KneeLanes.Add({Clear,FitLens(Clear),Cost,Masked});
                    return;
                }
                // A shortened throw boom can fit the case but leave
                // the carrier outside the centre guide. Keep looking
                // for a swept step before jumping to the near flank.
                // Retain the best fallback if both flanks are blocked.
                // The same constraint applies before releasing the load.
                // A step just outside the centre inset can hide a legal
                // one, then force a cut across the carrier on recovery.
                if((HandPan||Departing||ShortRebound)&&!InsideGate(D)) {
                    if(Error==DBL_MAX&&Cost<OutsideCost) {Goal=Clear;OutsideCost=Cost;}
                    // The centre guide sits inside the actual view.
                    // Keep a swept step in that margin when the pane
                    // leaves no room to reach the guide in this tick.
                    const double Width=FrameGate(D)*D.X;
                    if(!RecoverCore&&Cost<EdgeCost&&FMath::Abs(D.Y)<Width&&
                        FMath::Abs(D.Z)<Width/StreetLens::Aspect) {
                        EdgeEye=Clear;
                        EdgeCost=Cost;
                    }
                    return;
                }
                if(SplitCentre.IsSet()&&!RecoverCore&&!Obstructed&&Foreground==0.&&Clip==0.&&
                    V::Distance(Clear,PriorEye)<=MaxSlew+.01&&
                    !SplitLanes.ContainsByPredicate([&](const auto& Old){return Old.Eye.Equals(Clear,.01);}))
                    SplitLanes.Add({Clear,FitLens(Clear),Cost,Masked});
                if(Sleeve&&!RecoverCore&&!Obstructed&&Foreground==0.&&Clip==0.&&
                    !SleeveLanes.ContainsByPredicate([&](const auto& Old){return Old.Eye.Equals(Clear,.01);}))
                    SleeveLanes.Add({Clear,Cost,Masked});
                // Clear the whole torso before spending the last step
                // on a foot. Retreating to fit a toe can trap the eye
                // behind the advancing bonnet.
                int Pass=0;
                // Keep the chest visible before spending room on the
                // extremities. A clear path to the hips alone can show
                // just a thin slice of the body around the corner.
                if(CityBlocked&&InsideGate(D)&&!Obstructed&&
                   !World->LineTraceTestByChannel(Clear,Root,ECC_Visibility,Query))
                    Pass=1+int(!World->LineTraceTestByChannel(Clear,Root-Right*(.55*R),ECC_Visibility,Query))+
                        int(!World->LineTraceTestByChannel(Clear,Root+Right*(.55*R),ECC_Visibility,Query))+
                        int(!World->LineTraceTestByChannel(Clear,Root-Up*(.65*R),ECC_Visibility,Query))+
                        2*int(StreetLens::CoreFits(D,R,StreetLens::OrbitFOV(D,R)));
                // Prefer a bounded retreat with clear head and chest
                // to climbing another storey to keep the feet in view.
                if(CityCorner&&Pass>0&&V::DistSquared(Clear,PriorEye)<=FMath::Square(MaxSlew+.01)&&
                   V::Dist(Clear,Pivot)<=FMath::Max(CornerRoom+.02*R,V::Dist(PriorEye,Pivot)-.42*MaxSlew)&&
                   !World->LineTraceTestByChannel(Clear,Chest,ECC_Visibility,Query))
                    Pass+=7;
                if(Passing&&!Screened&&!Obstructed&&Crop<=.5*R)
                    Pass=(Foreground==0.?3:1)+int(Crop<=0.);
                if(CrossingLane) {
                    const double LaneStep=(Clear-PriorEye)|ExitSide;
                    // During an imminent sweep keep gaining clearance,
                    // even if a closer step briefly crops a planted foot.
                    const double Needed=SweptByCoach?FMath::Min(MaxSlew,CrossToSafety):Advance|ExitSide;
                    Pass=(!Screened&&!Obstructed?2:0)+int(LaneStep>=Needed-.01);
                }
                if(Pass!=BestPass?Pass>BestPass:Cost<Error) {
                    BestPass=Pass;
                    Goal=Clear;Error=Cost;CentreBlocked=Masked>0.||LostArc>R*.12;
                    HeelBlocked=Heel>0.;Cropped=Crop>0.;
                }
            };
            ResolveStep(Target);
            ResolveStep(PriorEye+Advance);
            if(CityLane&&Restricted&&L!=-DBL_MAX) {
                // Skirting a projecting slab can take a clear eye
                // outside the silhouette interval between two steps.
                // Use the current depth, not the distant end of the
                // boom, to fit the step along the surface of the slab.
                for(const V& At:{PriorEye,Goal}) {
                    const V Delta=LensToWorld.UnrotateVector(At-Start);
                    const V Local=LensToWorld.UnrotateVector(Root-At);
                    const double U=(FrameGate(Local)-Half)/(Wide-Half);
                    const double Low=FMath::Lerp(B,WideB,U)+Delta.X*FrameHeight(U);
                    const double High=FMath::Lerp(T,WideT,U)-Delta.X*FrameHeight(U);
                    if(Low>High||FMath::IsWithinInclusive(Delta.Z,Low,High)) continue;
                    const double Shift=FMath::Clamp(Delta.Z,Low,High)-Delta.Z;
                    const V Place=At+Framing.RotateVector(Up)*Shift;
                    ResolveStep(PriorEye+(Place-PriorEye).GetClampedToMaxSize(MaxSlew));
                }
            }
            if(LosingFlank) {
                // Both a retreat along the current line of sight and
                // a move across it can regain the same screen margin.
                // Keep the entire eye chord on this side of the corner.
                const V Inward=Right*FMath::Sign(LanePose.Y);
                for(double Away:{.0,.71,2.}) {
                    const V Nudge=(Inward-Framing.Vector()*Away).GetSafeNormal()*MaxSlew;
                    ResolveStep(PriorEye+Nudge);
                    ResolveStep(PriorEye+(Nudge+Up*MaxSlew).GetClampedToMaxSize(MaxSlew));
                }
            }
            if(CityCorner) {
                const V Retreat=Pivot-PriorEye;
                const V Shorten=Retreat.GetClampedToMaxSize(FMath::Max(0.,Retreat.Size()-CornerRoom));
                ResolveStep(PriorEye+Shorten.GetClampedToMaxSize(MaxSlew));
                ResolveStep(PriorEye+(Shorten+Advance).GetClampedToMaxSize(MaxSlew));
                // Keep a high path available when a lower one is blocked.
                const V Raise=Framing.RotateVector(Up)*MaxSlew;
                ResolveStep(PriorEye+Raise);
                ResolveStep(PriorEye+(Advance+Raise).GetClampedToMaxSize(MaxSlew));
                ResolveStep(PriorEye+(Raise-Framing.Vector()*MaxSlew).GetClampedToMaxSize(MaxSlew));
            }
            if(CityFace.IsValidBlockingHit()) {
                // Reach the near side of the obstructing plane before
                // sliding along it. A direct step towards the desired
                // orbit can ride the return wall for the entire turn.
                const V Out=CityFace.Normal;
                const double Retreat=FMath::Max(.0,((CityFace.Location-PriorEye)|Out)+.5);
                const V BackOff=Out*Retreat;
                const V Along=V::VectorPlaneProject(Target-PriorEye,Out);
                ResolveStep(PriorEye+BackOff.GetClampedToMaxSize(MaxSlew));
                ResolveStep(PriorEye+(BackOff+Along.GetClampedToMaxSize(MaxSlew)).GetClampedToMaxSize(MaxSlew));
            }
            if(CrossingLane) ResolveStep(PriorEye+ExitSide*MaxSlew);
            if((FramePair&&RivalCrop(PriorEye,FrameRims)>0.)||
               (BoxedPair&&BoomRay.SizeSquared()<Back*Back)) {
                // Extend the current line to the player. A vertical lift
                // can hit the canopy, while this sweep keeps the player
                // in the same part of the frame and draws the rival in.
                const double StepBack=FMath::Min(MaxSlew,Back-BoomRay.Size());
                ResolveStep(PriorEye+BoomRay.GetSafeNormal()*StepBack);
                // The centre ray can clear a canopy while the shoulder
                // catches its hem. Try keeping the upper rim in place
                // through the same bounded sweep before turning aside.
                if(FrameRims) ResolveStep(PriorEye+(BoomRay-Up*R).GetSafeNormal()*StepBack);
            }
            if(Guarding) {
                // A lock turn can carry the old eye just outside the
                // stride margin. Test the closest point at that depth
                // before committing to a full diagonal camera move.
                const V PriorLocal=Framing.UnrotateVector(PriorEye-Root);
                const double SideRoom=-.733*PriorLocal.X-1.55*R;
                const double TopRoom=-.41*PriorLocal.X-1.53*R;
                if(SideRoom>=0.&&TopRoom>=0.) {
                    const V Fit(PriorLocal.X,FMath::Clamp(PriorLocal.Y,-SideRoom,SideRoom),
                        FMath::Clamp(PriorLocal.Z,-TopRoom,TopRoom));
                    if(!Fit.Equals(PriorLocal,.01))
                        ResolveStep(PriorEye+Framing.RotateVector(Fit-PriorLocal).GetClampedToMaxSize(MaxSlew));
                }
            }
            if(HeelBlocked) {
                // Keep extending the arm while easing the pan.
                const V Slide=V::VectorPlaneProject(Advance,Framing.Vector());
                ResolveStep(PriorEye+Advance-Slide*.5);
                ResolveStep(PriorEye+Advance-Slide);
            }
            // Even a reachable step can put the centre of the chest
            // behind a post. Try adjacent positions within this frame.
            if(CentreBlocked||Cropped||Error==DBL_MAX||V::Distance(Goal,PriorEye)>MaxSlew+1.) {
                ResolveStep(PriorEye);
                // The old eye can still see the chest past the free edge
                // of a moving sheet after the rotated boom hits it.
                ResolveStep(Camera+Motion);
                // The path past a canopy may need a vertical step
                // before there is room to advance toward the wrist.
                if(Guarding||(Departing&&Recoiling)||(CentreBlocked&&CrestCovered)) {
                    // A long frame can overshoot the space above
                    // the heels. Stop at the same margin as the
                    // desired orbit while clearing the wrist.
                    const V Local=Framing.UnrotateVector(Root-PriorEye);
                    const double Rise=FMath::Clamp(.41*Local.X+Local.Z-1.53*R,.0,MaxSlew);
                    if(Rise>0.) ResolveStep(PriorEye+Framing.RotateVector(Up)*Rise);
                    ResolveStep(PriorEye-Up*MaxSlew);
                }
                if(Departing||CutFocus.IsSet()) {
                    if(Departing&&CastTouch) {
                        // Move along the clearance gradient of the
                        // actual contact. A low corner can show below
                        // the shoulder before it clears either side.
                        const V Rim=FMath::ClosestPointOnSegment(Pivot,PriorEye,CastTouch->Hit.ImpactPoint);
                        const V Clear=Rim-Pivot;
                        if(!Clear.IsNearlyZero()&&Clear.SizeSquared()<FMath::Square(.82*R))
                            ResolveStep(PriorEye+Clear.GetSafeNormal()*MaxSlew);
                    }
                    // A narrow post can clear the lip before a full step
                    // moves the opposite rim behind the shoulder.
                    ResolveStep(PriorEye+Right*(MaxSlew*.5));
                    ResolveStep(PriorEye-Right*(MaxSlew*.5));
                }
                if(ShortRebound) {
                    // The lens widens on a short arm. Slide along the
                    // free side of the wider gate while backing out,
                    // spending a single step on the two axes.
                    const double Width=FrameGate(Framing.UnrotateVector(Root-PriorEye));
                    for(double Side:{-1.,1.})
                        ResolveStep(PriorEye+(Right*Side-Framing.Vector()*Width).GetSafeNormal()*MaxSlew);
                }
                // A mullion can graze the outside shoulder while the
                // requested pan points straight into it. Allow a plain
                // carry to step away without also dropping the boom.
                // A full step past the post can overshoot the stride
                // margin. Also try its tangent at the current depth.
                if(CentreBlocked&&PrintSide!=0.) {
                    const V Local=Framing.UnrotateVector(PriorEye-Root);
                    const double Room=-.733*Local.X-1.55*R+PrintSide*Local.Y;
                    if(Room>0.&&Room<MaxSlew) ResolveStep(PriorEye-Right*(PrintSide*Room));
                }
                if(Guarding||Passing||Departing||ShortRebound||HandPan||AcrossArm) {
                    ResolveStep(PriorEye+Right*MaxSlew);
                    ResolveStep(PriorEye-Right*MaxSlew);
                }
                for(const V& Shift:{Up,-Up,Right,-Right,-Framing.Vector(),Framing.Vector()})
                    ResolveStep(PriorEye+(Advance+Shift*MaxSlew).GetClampedToMaxSize(MaxSlew));
                // The boom can shorten just as a falling panel crosses
                // the direct step. Try sliding at the current depth too.
                // Adding the retreat to every trial can leave the lens
                // trapped on the same side of an overhang.
                // After a lock releases the old shoulder can still be
                // under the same awning. The free lens needs a way
                // up beside the hem before it can extend the boom.
                if(Cropped||((Targeting()||Restricted||SkirtPanel||WideRecovery||CityBlocked)&&(CentreBlocked||Error==DBL_MAX))) {
                    const V Vertical=Framing.RotateVector(Up);
                    for(double Side:{-1.,1.}) {
                        ResolveStep(PriorEye+Right*(Side*MaxSlew));
                        ResolveStep(PriorEye+Vertical*(Side*MaxSlew));
                        for(double Rise:{-1.,1.})
                            ResolveStep(PriorEye+(Right*Side+Vertical*Rise).GetSafeNormal()*MaxSlew);
                    }
                }
                // The ordinary step can end inside a moving shadow
                // while the unobstructed target is a whole boom away.
                // Try the short chord towards it before a full cut.
                if(CentreBlocked&&Advance.SizeSquared()>=MaxSlew*MaxSlew*.999)
                    ResolveStep(PriorEye+(Target-PriorEye).GetClampedToMaxSize(MaxSlew*1.65));
                if(Cropped||CentreBlocked) {
                    // A falling edge can leave less headroom than a
                    // vertical step takes. Slide the eye back along
                    // either edge of the frame. At a fixed aperture
                    // this preserves the projected margin on that side.
                    if(!Panels.IsEmpty()&&L!=-DBL_MAX) {
                        const V SubjectAtEye=Framing.UnrotateVector(Root-PriorEye);
                        const double GateAtEye=FrameGate(SubjectAtEye);
                        const double GateSlope=FrameHeight((GateAtEye-Half)/(Wide-Half));
                        for(double Rise:{-GateSlope,GateSlope})
                            ResolveStep(PriorEye+Framing.RotateVector(V(-1.,0.,Rise).GetSafeNormal())*MaxSlew);
                        // When retreating below a moving lip would lose
                        // the centre, move in along the guide instead.
                        // This lowers the ray to the upper shoulders
                        // without spending their remaining centre room.
                        if(UnderEdge&&!Targeting()&&!CameraLoad()) {
                            const V Lower=SubjectAtEye+V(1.,0.,GateSlope).GetSafeNormal()*MaxSlew;
                            const V Along=V(1.,0.,CentreSlope).GetSafeNormal()*MaxSlew;
                            if(Lower.Z>=CentreSlope*Lower.X&&InsideGate(SubjectAtEye-Along))
                                ResolveStep(PriorEye+Framing.RotateVector(Along));
                        }
                    }
                    // A collapsing panel can push the whole arc under a
                    // lintel. Back out along the street side of the panel
                    // before shortening the lens into a shoulder.
                    for(double Side:{-1.,1.}) for(double Rise:{0.,1.,-1.})
                        ResolveStep(PriorEye+(Right*Side+Up*Rise-Framing.Vector()).GetSafeNormal()*MaxSlew);
                    // A second wall may close off the retreat. Check
                    // the matching short diagonal under the free edge.
                    if(UnderEdge) for(double Side:{-1.,1.})
                        ResolveStep(PriorEye+Framing.RotateVector(V(1.,Side,-1.).GetSafeNormal())*MaxSlew);
                }
                // A step to the knee side can clear the joint but put
                // the post over the chest. Spend the rest of the same
                // step backing away, keeping the clear end of the arc.
                if(CentreBlocked&&HingeFocus.IsSet()) {
                    FCollisionQueryParams Sight=Query;
                    Sight.AddIgnoredComponent(Rival.Body);
                    auto HingeHidden=[&](V At) {
                        return World->LineTraceTestByChannel(At,*HingeFocus,ECC_Visibility,Sight);
                    };
                    V Retreat=-Dir(Framing.Vector());
                    V OpenSide=Right*FMath::Sign((*HingeFocus-Root)|Right);
                    if(HingeHidden(Goal)&&HingeHidden(PriorEye+Retreat*MaxSlew)&&
                       !HingeHidden(PriorEye+OpenSide*MaxSlew)) {
                        for(int Split=0;Split<8;++Split) {
                            const V Mid=Dir(Retreat+OpenSide);
                            if(HingeHidden(PriorEye+Mid*MaxSlew)) Retreat=Mid;
                            else OpenSide=Mid;
                        }
                        ResolveStep(PriorEye+OpenSide*MaxSlew,true);
                    }
                }
                // A shortened lock can be threading a gap between a
                // post and the awning. A full lateral step can trade
                // two clear rays for two blocked ones on the return.
                // Keep the closest equally good lane along this chord.
                if(FramePair&&Cropped&&Error<DBL_MAX) {
                    const V Pan=Goal-PriorEye;
                    // Preserve the reach of a boom extension. Only refine a pan.
                    if(2.*FMath::Square(Pan|Right)>Pan.SizeSquared()&&Pan.SizeSquared()>FMath::Square(StreetLens::SightRadius(R))) {
                        V From=PriorEye;
                        for(int Split=0;Split<4;++Split) {
                            const V Mid=(From+Goal)*.5;
                            const double PriorCost=Error;
                            ResolveStep(Mid);
                            if(Error==PriorCost) From=Mid;
                        }
                    }
                }
                // Keep the open side of the bracket. A few centimetres
                // can clear the edge. Recheck the whole swept chord and
                // silhouette when shortening the winning full step.
                if((HandPan||OuterDigit.IsSet())&&!CentreBlocked&&!Cropped&&Error<DBL_MAX&&!Goal.Equals(PriorEye,.01)&&
                    V::DistSquared(PriorEye,Goal)<=FMath::Square(MaxSlew+.01)) {
                    V BlockedEye=PriorEye+Advance;
                    // A shelf can move from one row of sight lines into
                    // the next. Sample near the desired eye first, before
                    // assuming there is only one clear interval.
                    const double RimStep=StreetLens::ProbeRadius(R)*.25;
                    for(const V& Shift:{Up,-Up,Right,-Right})
                        ResolveStep(PriorEye+(Advance+Shift*RimStep).GetClampedToMaxSize(MaxSlew),true);
                    for(int Split=0;Split<5&&!Goal.Equals(BlockedEye,.01);++Split) {
                        const V SightPoint=FMath::Lerp(BlockedEye,Goal,.5);
                        const double BestBefore=Error;
                        ResolveStep(SightPoint,true);
                        if(Error==BestBefore) BlockedEye=SightPoint;
                    }
                }
            }
            // Recoil can carry both prior orbits into a wall. A ray
            // back to the shoulder crosses it obliquely and may cost
            // more than one step. Try staying beside the wall first.
            if((HandPan||Departing)&&Error==DBL_MAX)
                ResolveStep(PriorEye+(Camera-PriorEye).GetClampedToMaxSize(MaxSlew));
            // A pan into a wall can leave only a narrow strip of
            // travel beside it. Fit the subject at the swept depth
            // before giving up that side of the room. Recheck both
            // the boom and the eye chord for the corrected step.
            if(Error==DBL_MAX) {
                const V Slide=SlideEye(PriorEye);
                const V D=Framing.UnrotateVector(Root-Slide);
                if(D.X>R&&!InsideGate(D)&&!Slide.Equals(PriorEye,.01)) {
                    const double Side=FMath::Max(.0,HalfGate(D)*D.X-StreetLens::GuideInset);
                    const double Rise=FMath::Max(.0,CentreSlope*D.X-StreetLens::GuideInset);
                    const V Fit(D.X,FMath::Clamp(D.Y,-Side,Side),FMath::Clamp(D.Z,-Rise,Rise));
                    ResolveStep(Root-Framing.RotateVector(Fit));
                    // The pane can consume most of a throw's camera step.
                    // If the centre guide is still out of reach, spend the
                    // remaining travel along the glass toward the clipped
                    // edge of the actual lens. Recheck both sweeps.
                    if(Error==DBL_MAX&&EdgeCost==DBL_MAX&&(Departing||ShortRebound)) {
                        const V StopStep=Slide-PriorEye;
                        const double Spare=FMath::Square(MaxSlew)-StopStep.SizeSquared();
                        if(Spare>0.) {
                            const double OpenWidth=FrameGate(D)*D.X;
                            const double OpenHeight=OpenWidth/StreetLens::Aspect;
                            const V Inside(D.X,FMath::Clamp(D.Y,-OpenWidth,OpenWidth),FMath::Clamp(D.Z,-OpenHeight,OpenHeight));
                            const V Tangent=V::VectorPlaneProject(Framing.RotateVector(D-Inside),StopStep.GetSafeNormal());
                            if(!Tangent.IsNearlyZero()) ResolveStep(Slide+Tangent.GetSafeNormal()*FMath::Sqrt(Spare));
                        }
                    }
                }
                // Recoil and a turn can carry the orbit more than one
                // step through a wall. If even the swept margin failed,
                // walk from the real eye before changing shoulders.
                if(Error==DBL_MAX&&EdgeCost==DBL_MAX&&(Departing||ShortRebound)&&
                   V::DistSquared(Slide,PriorEye)>FMath::Square(MaxSlew+.01)) {
                    StepOrigin=Camera;
                    ResolveStep(Camera+(Reachable-Camera).GetClampedToMaxSize(MaxSlew));
                    if(Error==DBL_MAX) ResolveStep(Camera+(Slide-Camera).GetClampedToMaxSize(MaxSlew));
                }
            }
            // End a tangent on the step sphere centred on the carried eye.
            auto EyeStride=[&](V Base,V Axis) {
                const V Offset=PriorEye-Base;
                const double Along=Offset|Axis;
                const double Spare=FMath::Square(MaxSlew)-Offset.SizeSquared()+Along*Along;
                return Spare>0.?Along+FMath::Sqrt(Spare):0.;
            };
            // The camera is still free but carrying it with the turn
            // would take it into a shelf. Spend the remaining travel
            // parallel to the blocking face, toward the exposed flank.
            const V OffCentre=Framing.UnrotateVector(Root-Goal);
            const bool SeekSide=TurningSide&&(FMath::Abs(OffCentre.Y)>=.68*OffCentre.X||
                V::DistSquared(PriorEye,Goal)>FMath::Square(MaxSlew+.01));
            if(SeekSide||TurningPast) {
                // A carton can turn the eye along its corner while
                // the boom runs into the broad face behind it.
                TOptional<V> OpenEdge;
                auto TangentStep=[&](V From,bool Early) {
                    FHitResult Shelf;
                    if(!World->SweepSingleByChannel(Shelf,From,PriorEye,FQuat::Identity,ECC_Camera,Probe,Query)||
                       !Shelf.IsValidBlockingHit()||Shelf.Normal.SizeSquared2D()<=UE_DOUBLE_SMALL_NUMBER) return false;
                    V Lane=(Up^Shelf.Normal).GetSafeNormal();
                    if((Lane|Right)*(Early?AtEye.Y:OffCentre.Y)<0.) Lane=-Lane;
                    // Pay for backing out to the shoulder probe's contact
                    // plane first. Both sweeps still start at the real poses.
                    V EyeBase=Camera;
                    if(Early) {
                        const V Normal=Dir(Shelf.Normal);
                        // Prefer the full face margin. If the step cannot reach
                        // that plane, the shoulder may have hit a rounded edge
                        // above the eye. Try the swept centre at that edge,
                        // still requiring both full probe sweeps below.
                        double StandOff=((Shelf.ImpactPoint-Camera)|Normal)+Probe.GetSphereRadius();
                        const double Backout=StandOff-((PriorEye-Camera)|Normal);
                        if(Backout>0.&&FMath::Square(Backout)+FMath::Square(PriorEye.Z-Camera.Z)>=FMath::Square(MaxSlew))
                            StandOff=(Shelf.Location-Camera)|Normal;
                        EyeBase+=Normal*FMath::Max(0.,StandOff);
                    }
                    const double AlongLane=EyeStride(EyeBase,Lane);
                    const V NearEye=EyeBase+Lane*AlongLane;
                    const V Offset=Framing.UnrotateVector(Root-NearEye);
                    const bool Guided=InsideGate(Offset);
                    if(Early&&(!Guided||FMath::Abs(Offset.Y)*AtEye.X>=FMath::Abs(AtEye.Y)*Offset.X||
                       (!SeekSide&&((NearEye-Goal)|Lane)<=0.&&
                        !World->SweepTestByChannel(Pivot,Goal,FQuat::Identity,ECC_Camera,Probe,Query)))) return false;
                    const double Width=FrameGate(Offset)*Offset.X;
                    if(AlongLane>0.&&Offset.X>R&&
                       (Guided||(FMath::Abs(Offset.Y)<Width&&FMath::Abs(Offset.Z)<Width/StreetLens::Aspect))&&
                       FMath::PointDistToSegment(Root,Camera,NearEye)>=1.46*R&&
                       !World->SweepTestByChannel(Pivot,NearEye,FQuat::Identity,ECC_Camera,Probe,Query)&&
                       !World->SweepTestByChannel(Camera,NearEye,FQuat::Identity,ECC_Camera,Probe,Query)&&
                       !World->LineTraceTestByChannel(NearEye,Root,ECC_Visibility,Query)) {
                        if(!Guided) {
                            OpenEdge=NearEye;
                            return false;
                        }
                        const double PreviousCost=Error;
                        Error=DBL_MAX;
                        ResolveStep(NearEye);
                        if(Error!=DBL_MAX) return true;
                        Error=PreviousCost;
                    }
                    return false;
                };
                const bool Advanced=TurningPast&&TangentStep(Pivot,true);
                if(!Advanced&&SeekSide&&!TangentStep(Camera,false)) TangentStep(Pivot,false);
                // During a fast turn a tray can keep both swept steps
                // outside the guide. Keep the visible edge of the frame
                // for this tick before jumping across the whole rack.
                if(OpenEdge.IsSet()&&!InsideGate(Framing.UnrotateVector(Root-Goal))) {
                    EdgeEye=*OpenEdge;
                    EdgeCost=0.;
                    Error=DBL_MAX;
                }
            }
            // Both sides of a slot can stop the slide before one step
            // can bring the core into view. Use the tangent of the
            // outgoing hit to back out, on the same side of the body.
            if(OnFlank&&Error==DBL_MAX&&EdgeCost==DBL_MAX&&Goal==Reachable&&
               (Goal.Equals(Camera,.01)||World->SweepTestByChannel(Pivot,Goal,FQuat::Identity,ECC_Camera,Probe,Query))) {
                FHitResult SlotHit;
                if(World->SweepSingleByChannel(SlotHit,Camera,Target,FQuat::Identity,ECC_Camera,Probe,Query)&&
                   SlotHit.IsValidBlockingHit()&&SlotHit.Normal.SizeSquared2D()>UE_DOUBLE_SMALL_NUMBER) {
                    V Escape=(Up^SlotHit.Normal).GetSafeNormal();
                    if((Escape|(Pivot-Camera))<0.) Escape=-Escape;
                    TOptional<V> SlotSight;
                    const double LowerSide=Camera.Z<Root.Z?-1.:1.;
                    for(double SlotHeight:{LowerSide,0.,-LowerSide}) {
                        const V Exit=(Escape+Up*SlotHeight).GetSafeNormal();
                        const double StrideOut=EyeStride(Camera,Exit);
                        if(StrideOut<=0.) continue;
                        V Next=Camera+Exit*StrideOut;
                        FHitResult Wall;
                        if(World->SweepSingleByChannel(Wall,Camera,Next,FQuat::Identity,ECC_Camera,Probe,Query)) {
                            if(Wall.bStartPenetrating) continue;
                            Next=Wall.Location+(Camera-Wall.Location).GetClampedToMaxSize(.25);
                        }
                        if(Next.Equals(Camera,.01)||V::Dist(Next,PriorEye)>MaxSlew+.01||V::Dist(Pivot,Next)<1.46*R||
                           World->OverlapBlockingTestByChannel(Next,FQuat::Identity,ECC_Camera,Probe,Query)||
                           FMath::PointDistToSegment(Root,Camera,Next)<1.46*R||
                           World->LineTraceTestByChannel(Next,Root,ECC_Visibility,Query)) continue;
                        if(!World->SweepTestByChannel(Pivot,Next,FQuat::Identity,ECC_Camera,Probe,Query)) {
                            SlotSight=Next;
                            break;
                        }
                        // On short steps the near clip can leave the corner
                        // before the full shoulder probe clears the rim.
                        if(!SlotSight.IsSet()&&!World->SweepTestByChannel(Pivot,Next,FQuat::Identity,ECC_Camera,
                            FCollisionShape::MakeSphere(StreetLens::SightRadius(R)),Query)) SlotSight=Next;
                    }
                    if(SlotSight.IsSet()) Goal=*SlotSight;
                }
            }
            // Only reconsider the ordinary swept choices. A clearer
            // arm cannot buy a crop, an extra obstruction or a cut.
            if(Sleeve&&Sleeve->bSectionVisible&&SleeveLanes.Num()>1) {
                SleeveLanes.Sort([](const auto& LeftLane,const auto& RightLane){return LeftLane.Cost<RightLane.Cost;});
                const auto& Lead=SleeveLanes[0];
                // Skip even the first mesh query when no swept step can
                // replace the winner under the same mask and pan limits.
                auto EligibleSleeve=[&](const FSleeveLane& Alt) {
                    if(Alt.Eye.Equals(Goal,.01)) return false;
                    // During recovery only keep an already swept prior eye.
                    // Replace just the shoulder estimate with the two real
                    // sight lines below. All other masks and costs still apply.
                    if(ShortRebound&&!Alt.Eye.Equals(PriorEye,.01)) return false;
                    const double Estimate=ShortRebound?HitMask(Alt.Eye)-HitMask(Lead.Eye):0.;
                    return Alt.Cost<=Error+2.*MaxSlew+Estimate*R*(Passing?.17:1.)&&Alt.Mask<=Lead.Mask+Estimate;
                };
                if(Lead.Eye.Equals(Goal,.01)&&Lead.Cost==Error&&SleeveLanes.ContainsByPredicate(EligibleSleeve)) {
                    const auto& Pose=CoverMesh->GetComponentTransform();
                    const auto* Fingers=ShortRebound?nullptr:CoverMesh->GetProcMeshSection(2);
                    auto* FollowLoad=ShortRebound?Recoiling:Departing;
                    const V Centre=FollowLoad->Bounds.Origin;
                    // The hand can still cover the case after the sleeve
                    // drops. Each visible section owns its own band boxes.
                    constexpr int Group=3*512;
                    TArray<FBox,TInlineAllocator<64>> ForearmBands;
                    TArray<FBox,TInlineAllocator<4>> FingerBands;
                    auto BandHit=[&](const FProcMeshSection& SleevePart,auto& Bands,V SleeveFrom,V SleeveTo) {
                        if(!FMath::LineBoxIntersection(SleevePart.SectionLocalBox,SleeveFrom,SleeveTo,SleeveTo-SleeveFrom)) return false;
                        const auto& ID=SleevePart.ProcIndexBuffer;
                        const auto& P=SleevePart.ProcVertexBuffer;
                        V Mark,Normal;
                        for(int k=0;k<ID.Num();k+=Group) {
                            const int Last=FMath::Min(k+Group,ID.Num());
                            if(Bands.Num()==k/Group) {
                                FBox SleeveBox(ForceInit);
                                for(int j=k;j<Last;++j) SleeveBox+=V(P[ID[j]].Position);
                                Bands.Add(SleeveBox);
                            }
                            if(!FMath::LineBoxIntersection(Bands[k/Group],SleeveFrom,SleeveTo,SleeveTo-SleeveFrom)) continue;
                            for(int j=k;j+2<Last;j+=3)
                                if(FMath::SegmentTriangleIntersection(SleeveFrom,SleeveTo,P[ID[j]].Position,
                                    P[ID[j+1]].Position,P[ID[j+2]].Position,Mark,Normal)) return true;
                        }
                        return false;
                    };
                    auto Covered=[&](V At,V Point) {
                        const V SleeveFrom=Pose.InverseTransformPosition(At);
                        const V SleeveTo=Pose.InverseTransformPosition(Point);
                        return BandHit(*Sleeve,ForearmBands,SleeveFrom,SleeveTo)||
                            (Fingers&&Fingers->bSectionVisible&&BandHit(*Fingers,FingerBands,SleeveFrom,SleeveTo));
                    };
                    auto Open=[&](V At,V Point) {
                        const V AimAt=Framing.UnrotateVector(Point-At);
                        const double SpanAt=FrameGate(Framing.UnrotateVector(Root-At))*AimAt.X;
                        if(FMath::Abs(AimAt.Y)>SpanAt||FMath::Abs(AimAt.Z)>SpanAt/StreetLens::Aspect) return false;
                        const auto Obstacle=Trace(At,Point,0.,Player.Body,FollowLoad);
                        return (!Obstacle.bBlockingHit||V::DistSquared(Obstacle.ImpactPoint,Point)<1.)&&!Covered(At,Point);
                    };
                    if(Covered(Goal,ShortRebound?ReleaseView.Contact:Centre)) for(const auto& Alt:SleeveLanes) {
                        if(!EligibleSleeve(Alt)||!Open(Alt.Eye,Centre)) continue;
                        if(ShortRebound&&!Open(Alt.Eye,ReleaseView.Contact)) continue;
                        if(CastTouch&&!Open(Alt.Eye,CastTouch->Hit.ImpactPoint)) continue;
                        Goal=Alt.Eye;
                        break;
                    }
                }
            }
            // A moving wall can overtake the previous eye and leave
            // every local step inside the wall or inside the player.
            // Find either tangent beside the shoulder, then recheck
            // the eye chord and the full framing cost as usual.
            if(Error==DBL_MAX&&EdgeCost<DBL_MAX) Goal=EdgeEye;
            else if(Error==DBL_MAX||!InsideGate(FitLens(Goal).UnrotateVector(Root-Goal))) {
                // An open local step can still miss the centre guide.
                // Keep its travel budget when approaching either flank.
                // Carrying the orbit with the body can put its origin in a
                // rail while the actual eye still has a clear bounded step.
                // Recheck the winning chord from the last published eye.
                LostEye=Error==DBL_MAX||
                    (World->OverlapBlockingTestByChannel(PriorEye,FQuat::Identity,ECC_Camera,Probe,Query)&&
                     (World->OverlapBlockingTestByChannel(Camera,FQuat::Identity,ECC_Camera,Probe,Query)||
                      World->SweepTestByChannel(Camera,Goal,FQuat::Identity,ECC_Camera,Probe,Query)));
                RecoverCore=true;
                Error=DBL_MAX;
                BestPass=0;
                for(double Side:{.58,-.58}) {
                    const V Flank=Pivot+(Right*Side-Framing.Vector())*Radius;
                    const V End=Sweep(Flank);
                    const V TangentEye=End+(Pivot-End).GetClampedToMaxSize(.5);
                    ResolveStep(LostEye?TangentEye:PriorEye+(TangentEye-PriorEye).GetClampedToMaxSize(MaxSlew));
                }
            }
            // Reuse the actual resolver after selection, before any
            // alternatives can write to the camera or the selected cost.
            if(KneeFocus.IsSet()&&!RecoverCore&&World->LineTraceTestByChannel(Goal,*KneeFocus,ECC_Visibility,Query)) {
                KneeOnly=true;
                ResolveStep(Goal);
                ResolveStep(PriorEye);
                for(const V& Axis:{Right,-Right,Dir(Up^(Root-PriorEye)),Dir((Root-PriorEye)^Up)}) {
                    ResolveStep(PriorEye+Axis*MaxSlew);
                    ResolveStep(PriorEye+(Advance+Axis*MaxSlew).GetClampedToMaxSize(MaxSlew));
                }
            }
        }
        // A low orbit can clear the core and still run into a planted
        // calf. Protect the same round lens against the published skin.
        // Resolve only the chosen step, after any slide along scenery.
        if(AgainstBack&&!Targeting()&&!Held&&Player.Hide&&Player.Hide->IsVisible()) {
            const double Width=Probe.GetSphereRadius();
            const V TravelEnd=Goal;
            double Room=LensClearance(Player,Goal,Width);
            if(Room<Width) {
                auto Offer=[&](V At) {
                    if(Room>=Width||At.Equals(Goal,.01)||V::DistSquared(At,PriorEye)>FMath::Square(MaxSlew+.01)||
                       FMath::PointDistToSegment(Root,Camera,At)<FMath::Min(R,V::Dist(Camera,Root))-.01) return;
                    FHitResult Check;
                    if(World->SweepSingleByChannel(Check,Camera,At,FQuat::Identity,ECC_Camera,Probe,Query)||
                       World->OverlapBlockingTestByChannel(At,FQuat::Identity,ECC_Camera,Probe,Query)) return;
                    const double Space=LensClearance(Player,At,Width);
                    if(Space>Room&&!SkinBlocker(Player,Camera,At,nullptr)) {Room=Space;Goal=At;}
                };
                Offer(Reachable);
                const V Out=(TravelEnd-Root).GetSafeNormal();
                if(Room<Width) Offer(SlideEye(TravelEnd+Out*(Width-Room+.25)));
                if(Room<Width) Offer(SlideEye(TravelEnd+Out*Width*2.));
                // The shelf can also take up all the room behind a
                // foot. Keep advancing around it on the open side.
                const V Advance=TravelEnd-PriorEye;
                const V Skirt=(Out^Advance).GetSafeNormal();
                for(double Side:{1.,-1.}) if(Room<Width) {
                    const V Along=(Advance+Skirt*(MaxSlew*Side)).GetClampedToMaxSize(MaxSlew);
                    Offer(SlideEye(PriorEye+Along));
                }
                Offer(FMath::Lerp(PriorEye,TravelEnd,.5));
                Offer(PriorEye);
                Offer(Camera+Motion);
            }
        }
    }
    if(ControlRun) {
        int Hidden=0;
        FHitResult Centre;
        for(double Level:{-.40,.0,.40}) for(double Side:{-.55,.0,.55}) {
            FHitResult Block;
            if(World->LineTraceSingleByChannel(Block,Goal,Root+(Up*Level+Right*Side)*R,ECC_Visibility,Query)) {
                if(Level==.0&&Side==.0) Centre=Block;
                ++Hidden;
            }
        }
        const auto* Blocker=Parts.Find(Centre.GetComponent());
        UE_LOG(LogTemp,Display,TEXT("Orbit cover %d masked %d eye %s centre %s finish %s"),
            Frame-48,Hidden,*Goal.ToCompactString(),*GetNameSafe(Centre.GetComponent()),
            Blocker?*Blocker->Finish:TEXT("other"));
        const V From=Lens.UnrotateVector(Camera+Motion-Root);
        const V To=Framing.UnrotateVector(Goal-Root);
        if(V::Dist(From,To)>R*.68) {
            FHitResult Wall;
            World->SweepSingleByChannel(Wall,Pivot,Root+Framing.RotateVector(From),FQuat::Identity,ECC_Camera,Probe,Query);
            UE_LOG(LogTemp,Display,TEXT("Orbit step %d from %s to %s obstruction %s slot %d dt %.4f"),
                Frame-48,*From.ToCompactString(),*To.ToCompactString(),*GetNameSafe(Wall.GetComponent()),Wall.Item,Dt);
        }
    }
    if(Frame<=1&&FParse::Param(FCommandLine::Get(),TEXT("StreetWrite"))) {
        FHitResult Obstacle;
        World->LineTraceSingleByChannel(Obstacle,Goal,Root+Up*44,ECC_Camera);
        if(Obstacle.bBlockingHit||V::Dist(Goal,Root)<1.35*R)
            UE_LOG(LogTemp,Display,TEXT("Occluded eye %s core %s yaw %.2f gap %.1f object %s slot %d"),
                *Goal.ToCompactString(),*Root.ToCompactString(),View.Yaw,V::Dist(Goal,Root),*GetNameSafe(Obstacle.GetComponent()),Obstacle.Item);
    }
    // A folded body can fit well inside the real gate while its
    // padded sphere extends past a side plane. Keep the requested
    // turn if the projected skin and the opponent already fit it.
    const Rot Fitted=FitLens(Goal);
    bool BothInView=false;
    if(Targeting()&&!Held&&L!=-DBL_MAX&&Fitted.Yaw!=Framing.Yaw) {
        const V Subject=Root-Goal;
        const V Local=LensToWorld.UnrotateVector(Subject);
        // Use the same centre allowance as the swept eye. Returning to
        // the narrow gate here turns the lock even with both actors visible.
        if(FrameLoss(LensToWorld.UnrotateVector(Goal-Start),Local,FrameGate(Local),CentreWidth(Local))==0.) {
            const auto& Foe=WatchingScout()?Scout:Rival;
            BothInView=StreetLens::LockYaw(Framing,Subject,0.,TrackedPosition()-Goal,Foe.Radius(),
                StreetLens::OrbitFOV(Local,R))==Framing.Yaw;
        }
    }
    if(!BothInView) Framing=Fitted;
    // The swept eye determines how much room each combatant has.
    // Pitching from the previous eye can shorten the next boom and
    // reverse both corrections on every retreating step. Split the
    // angle from the accepted eye within the existing pitch budget.
    if(PitchFollow&&Targeting()&&!Held&&!LockedWrist&&!HoldingWrist&&!Separating&&
       FMath::Abs(FMath::FindDeltaAngleDegrees(Framing.Yaw,View.Yaw))<=.001) {
        const V Near=Framing.UnrotateVector(Root-Goal);
        const V Far=Framing.UnrotateVector(TrackedPosition()-Goal);
        if(Near.X>R&&Near.Z<0.&&Far.X>R&&Far.Z>0.) {
            const double Edge=CentreWidth(Near)/StreetLens::Aspect;
            if(Far.Z>Far.X*Edge&&-Near.Z<Near.X*Edge) {
                const double NearAngle=FMath::Atan2(Near.Z,Near.X);
                const double Mid=.5*(FMath::Atan2(Far.Z,Far.X)+NearAngle);
                // The aperture can open much wider than the player guide.
                // Only spend the room below the player at the swept eye.
                double PairPitchStep=FMath::RadiansToDegrees(Mid);
                if(OpenFight) PairPitchStep=FMath::Min(PairPitchStep,FMath::RadiansToDegrees(NearAngle)+StreetLens::LockRim(Near.X,Near.Z));
                const double Balanced=Framing.Pitch+PairPitchStep;
                OrbitTrim=FMath::Clamp(View.Pitch-Balanced,FMath::Max(.0,PriorTrim-90.*Dt),PriorTrim+108.*Dt);
                Framing.Pitch=FMath::Max(-76.,View.Pitch-OrbitTrim);
            }
        }
    }
    if(KneeFocus.IsSet()) {
        FHitResult KneeScreen;
        FCollisionQueryParams KneeQuery=Query;
        KneeQuery.AddIgnoredComponent(Rival.Body);
        if(World->LineTraceSingleByChannel(KneeScreen,Goal,*KneeFocus,ECC_Visibility,KneeQuery)) {
            UE_LOG(LogTemp,Display,TEXT("Knee screen %d leg %d search %d mast %d object %s part %d point %s eye %s trials %d"),
                Frame-48,KneeLeg,int(KneeSearch),int(KneeScreen.GetComponent()==LampMasts),*GetNameSafe(KneeScreen.GetComponent()),
                KneeScreen.Item,*KneeFocus->ToCompactString(),*Goal.ToCompactString(),KneeLanes.Num());
            for(const auto& Alt:KneeLanes) {
                auto Open=[&](V Point) {
                    const V Local=Alt.Aim.UnrotateVector(Point-Alt.Eye);
                    return FMath::Abs(Local.Y)<=.733*Local.X&&FMath::Abs(Local.Z)<=.398*Local.X&&
                        !World->LineTraceTestByChannel(Alt.Eye,Point,ECC_Visibility,KneeQuery);
                };
                UE_LOG(LogTemp,Display,TEXT("Knee lane %d chosen %d eye %s cost %.2f mask %.3f world %d%d%d%d"),
                    Frame-48,int(Alt.Eye.Equals(Goal,.01)),*Alt.Eye.ToCompactString(),Alt.Cost,Alt.Mask,
                    int(Open(Root)),int(Open(Rival.Pos())),int(Open(Rival.Flexor.At(1.))),int(Open(*KneeFocus)));
            }
        }
    }
    if(SplitCentre.IsSet()&&Player.Torn.IsValid()) {
        const V SplitPalm=Rival.Flexor.At(1.),SplitBulk=Player.Torn->Bounds.Origin;
        FCollisionQueryParams SplitSight=Query;
        SplitSight.AddIgnoredComponent(Rival.Body);
        FCollisionQueryParams SplitPiece=SplitSight;
        SplitPiece.AddIgnoredComponent(Player.Torn.Get());
        auto SplitReceipt=[&](V FromEye,Rot FromLens,bool Chosen,double LaneCost,double LaneMask) {
            auto SplitOpen=[&](V Point,bool Piece) {
                const V Test=FromLens.UnrotateVector(Point-FromEye);
                return FMath::Abs(Test.Y)<=.733*Test.X&&FMath::Abs(Test.Z)<=.398*Test.X&&
                    !World->LineTraceTestByChannel(FromEye,Point,ECC_Visibility,Piece?SplitPiece:SplitSight);
            };
            double CutCm=0.,BulkCm=0.,PalmCm=0.;
            const auto* CutBy=SkinBlocker(Player,FromEye,*SplitCentre,&CutCm);
            const auto* BulkBy=SkinBlocker(Player,FromEye,SplitBulk,&BulkCm);
            SkinBlocker(Player,FromEye,SplitPalm,&PalmCm);
            UE_LOG(LogTemp,Display,TEXT("Split lane %d chosen %d eye %s cost %.2f mask %.3f world %d%d%d%d cut %s %.2f bulk %s %.2f fist %.2f"),
                Frame-48,int(Chosen),*FromEye.ToCompactString(),LaneCost,LaneMask,
                int(SplitOpen(SplitPalm,false)),int(SplitOpen(Rival.Pos(),false)),int(SplitOpen(*SplitCentre,true)),int(SplitOpen(SplitBulk,true)),
                CutBy?CutBy:TEXT("clear"),CutCm,BulkBy?BulkBy:TEXT("clear"),BulkCm,PalmCm);
        };
        UE_LOG(LogTemp,Display,TEXT("Split edge %d root %s prior %s slew %.2f cut %s bulk %s fist %s"),
            Frame-48,*Root.ToCompactString(),*(Camera+Motion).ToCompactString(),StreetLens::OrbitStep(R,Dt),
            *SplitCentre->ToCompactString(),*SplitBulk.ToCompactString(),*SplitPalm.ToCompactString());
        const auto* SelectedLane=SplitLanes.FindByPredicate([&](const auto& It){return It.Eye.Equals(Goal,.01);});
        SplitReceipt(Goal,Framing,true,SelectedLane?SelectedLane->Cost:-1.,SelectedLane?SelectedLane->Mask:-1.);
        for(const auto& Alt:SplitLanes) if(!Alt.Eye.Equals(Goal,.01))
            SplitReceipt(Alt.Eye,Alt.Aim,false,Alt.Cost,Alt.Mask);
    }
    Camera=Goal;
    Lens=Framing;
    if(ControlRun) {
        UE_LOG(LogTemp,Display,TEXT("Orbit %d %.2f %.2f arm %.2f"),Frame-48,Lens.Yaw,Lens.Pitch,ArmFraction);
        if(Targeting()) {
            const auto& Foe=WatchingScout()?Scout:Rival;
            const V Mark=TrackedPosition();
            FCollisionQueryParams Sight=Query;
            Sight.AddIgnoredComponent(Foe.Body);
            FHitResult ScreenHit;
            World->LineTraceSingleByChannel(ScreenHit,Goal,Mark,ECC_Visibility,Sight);
            UE_LOG(LogTemp,Display,TEXT("Lock sight %d body %.3f bearing %.3f command %.3f lens %.3f local %s stop %s slot %d"),
                Frame-48,(Mark-Root).Rotation().Yaw,LockBearing,View.Yaw,Lens.Yaw,
                *Lens.UnrotateVector(Mark-Goal).ToCompactString(),*GetNameSafe(ScreenHit.GetComponent()),ScreenHit.Item);
        }
        // Controls records the incoming state. This is the pose actually
        // offered to the camera after the same frame's key press.
        UE_LOG(LogTemp,Display,TEXT("Sail pose %d web %.2f area %.6f vertical %.1f"),
            Frame-48,Web.Opening,Web.Area,Player.Body->GetPhysicsLinearVelocity().Z);
        if(PlaySlot==0) UE_LOG(LogTemp,Display,TEXT("Hatch feet %d mass %.3f fold %.3f curl %.3f plants %d mask %x speed %.1f"),
            Frame-48,Player.Mass,Player.HatchFold,Player.Curl,Player.Plants.Num(),Player.SupportMask,
            Player.Body->GetPhysicsLinearVelocity().Size2D());
        const V At=Lens.UnrotateVector(Root-Camera);
        UE_LOG(LogTemp,Display,TEXT("Player screen %d %.1f %.1f %.1f radius %.1f"),Frame-48,At.X,At.Y,At.Z,R);
    }
}

// Converge at the visible surface. Objects between the camera and
// the player must never pull a strike back through the shoulder.
V FStreet::SightAim(V From,FHitResult* SightHit) const
{
    if(Targeting()) return (TrackedPosition()-From).GetSafeNormal();
    const V Ray=View.Vector();
    // Input precedes the post-physics camera tick. Rotate the last
    // resolved boom through this frame's raw mouse motion.
    const V Root=Player.Pos();
    const auto Rebase=View.Pitch>15.25?Rot(Lens.Pitch,View.Yaw,0.):View;
    const V Eye=Root+Rebase.RotateVector(Lens.UnrotateVector(Camera-Root));
    const V Start=Eye+Ray*FMath::Max(0.,((From-Eye)|Ray)+Player.Radius()*.4);
    const auto Hit=Trace(Start,Start+Ray*12000.,0.,Player.Body,Held);
    if(!Hit.bBlockingHit||Hit.bStartPenetrating) return Ray;
    if(SightHit) *SightHit=Hit;
    return (Hit.ImpactPoint-From).GetSafeNormal();
}

// Queue input through the player controller for the next input tick.
// No direct changes to pose, camera, stance, position or velocity.
void FStreet::ReplayControls(APlayerController* PC,float Dt)
{
    const int Sample=Frame-48;
    if(Sample<0) return;
    const int Hz=ReviewRate();
    const int Shot=Sample*24/Hz;
    if(!Sample) UE_LOG(LogTemp,Display,TEXT("Replay clock %d Hz step %.7f"),Hz,Dt);
    if(Sample>0&&Shot==(Sample-1)*24/Hz) return;
    auto* Viewport=World->GetGameViewport()->Viewport;
    const auto Device=FInputDeviceId::CreateFromInternalId(0);
    auto Key=[&](FKey Button,int Start,int Stop) {
        if(Shot==Start||Shot==Stop)
            PC->InputKey(FInputKeyEventArgs(Viewport,Device,Button,Shot==Start?IE_Pressed:IE_Released,FPlatformTime::Cycles64()));
    };
    auto Axis=[&](FKey Button,float Amount) {
        PC->InputKey(FInputKeyEventArgs(Viewport,Device,Button,Amount,Dt,1,FPlatformTime::Cycles64()));
    };
    auto Hold=[&](FKey Button,bool Press) {
        if(Press!=PC->IsInputKeyDown(Button)) Key(Button,Press?Shot:-1,Press?-1:Shot);
    };
    if(FParse::Param(FCommandLine::Get(),TEXT("StreetGiantStrikes"))) {
        // Strike opposing elevations with the same draw.
        const double Yaw=Shot<123?34.:-34.;
        auto Pan=[](double Angle,double Sensitivity) {
            return FMath::Clamp(FMath::RoundToInt(.25*Rot::NormalizeAxis(Angle)/Sensitivity),-30,30);
        };
        Axis(EKeys::MouseX,Pan(Yaw-View.Yaw,Tune.MouseYaw));
        // Aim at the masonry between the shop lintel and the first balcony.
        Axis(EKeys::MouseY,Pan(-5.-View.Pitch,Tune.MousePitch));
        Key(EKeys::H,30,70);
        Key(EKeys::J,35,62);
        Key(EKeys::J,170,197);
        return;
    }
    if(FParse::Param(FCommandLine::Get(),TEXT("StreetDefence"))) {
        // Watch the windup through the normal lock. The key events
        // reach ReadStep and ReadCombat on the next input tick.
        const bool DuelLive=Player.Body&&Rival.Body&&!Defeat&&!Won&&Stage==Hunting&&Shot<90*24-2;
        const bool FreeHand=DuelLive&&!Counter.Turning();
        const double Gap=FreeHand?V::Dist2D(Player.Pos(),Rival.Pos()):0.;
        const bool FullDraw=Rival.Power>=.78f&&Rival.Power<1.f&&Rival.ChargeLimit()>=1.f;
        const float Draw=FullDraw?1.f:.78f;
        const float SinceStep=Time-Counter.DodgeAt;
        const bool Outgoing=Rival.Swing>.16f&&!Rival.Connected;
        const bool MissGuard=Shot>=84*24;
        const bool TakeWrist=Counter.Released<0.f&&(Shot<7*24||(Shot>=31*24&&Shot<38*24));
        const bool TurnAside=!TakeWrist&&Rival.Mass>50.f&&
            ((Shot>=8*24&&Shot<11*24)||(Shot>=44*24&&Shot<47*24));
        const bool Answer=!TakeWrist&&!TurnAside&&!MissGuard;
        // A catch needs space for a step before opening the fingers.
        // To counter instead, slip as the fist reaches full draw.
        const bool Threat=TakeWrist?Rival.Charge>=Draw-.16f:
            (Rival.Charge>=Draw-.08f||Outgoing);
        const bool StepNow=FreeHand&&!MissGuard&&!TurnAside&&Threat&&SinceStep>.8f&&
            Player.ReadyToAct()&&Player.Energy>=FCreature::DodgeCost&&!PC->IsInputKeyDown(EKeys::LeftShift);
        const bool LeftStep=TakeWrist||((Shot/(6*24))%2==0);
        const bool Fingers=TakeWrist&&(Rival.Charge>=Draw-.11f||(SinceStep<.3f&&Outgoing));
        const bool Block=TurnAside&&(Rival.Charge>=Draw||Outgoing);
        const bool Riposte=FreeHand&&Answer&&Rival.Mass>55.f&&SinceStep<.39f&&
            Rival.Evaded==FCreature::EEvasion::Late;
        // Walk round the guard between attacks. Close the gap after a
        // throw or a late slip. Stay in range for the last unguarded blow.
        const bool Circle=FreeHand&&!MissGuard&&!TakeWrist&&!Riposte&&!StepNow&&
            Rival.Charge<=0.f&&Rival.Swing<=0.f&&SinceStep>.5f&&Gap<480.;
        Hold(EKeys::Z,Circle);
        Hold(EKeys::W,FreeHand&&!StepNow&&!Circle&&Gap>(Riposte||MissGuard?235.:505.));
        Hold(EKeys::A,(StepNow||Circle)&&LeftStep);
        Hold(EKeys::D,(StepNow||Circle)&&!LeftStep);
        Hold(EKeys::LeftShift,StepNow);
        Hold(EKeys::K,DuelLive&&(Counter.Turning()?Counter.Arc<46.:Fingers||Block));
        Hold(EKeys::J,Riposte);
        return;
    }
    if(FParse::Param(FCommandLine::Get(),TEXT("StreetDuel"))) {
        const bool Live=Player.Body&&Rival.Body&&!Defeat&&!Won&&Stage==Hunting&&Shot<1438;
        const double Gap=Live?V::Distance(Player.Pos(),Rival.Pos()):0.;
        const double R=Live?Player.Radius():0.,OtherRadius=Live?Rival.Radius():0.;
        // Follow a heavy blow with a short pin if the rival stayed close.
        // Hold the original modifier through the whole stroke and pin.
        const bool Winding=Player.Charge>0.f;
        const bool Point=(Winding||Player.Swing>0.f)?Player.Pierce:
            Player.Power>=.78f&&Gap<R*FCreature::ReachScale(.57)+OtherRadius;
        const float Draw=Point?.57f:1.f;
        const double Reach=R*FCreature::ReachScale(Draw)+OtherRadius;
        const bool Danger=Rival.Charge>.53f||(Rival.Swing>.16f&&!Rival.Connected);
        const bool Step=Live&&Danger&&!Winding&&Player.ReadyToAct()&&Time-Counter.DodgeAt>.78f&&
            Player.Energy>=FCreature::DodgeCost&&!PC->IsInputKeyDown(EKeys::LeftShift);
        // Forecast the pad sweep relative to the moving target. Keep
        // tracking at full draw while the target is out of the arc.
        bool Release=false;
        if(Live&&Winding) {
            const double Travel=.16/FCreature::StrokeRate(Player.Charge);
            const V Relative=Player.Body->GetPhysicsLinearVelocity()-Rival.Body->GetPhysicsLinearVelocity();
            const V End=Player.StrokePoint(Player.Charge,1.)+Relative*Travel;
            const double Contact=OtherRadius+R*Player.StrikePad(Player.Charge);
            Release=(Player.Charge>=Draw||Danger)&&
                FMath::PointDistToSegment(Rival.Pos(),Player.StrokePoint(Player.Charge,0.),End)<=Contact;
        }
        const bool Begin=Live&&Gap<=Reach+Player.RunSpeed()*Draw*Tune.ChargeTime&&
            Player.Energy>=10.f+30.f*Draw&&Rival.Mass>(Point?12.f:24.f)&&!Danger;
        const bool CloseIn=Live&&!Step&&Player.Barb.Damage<=0.f&&Gap>.7*Reach;
        Hold(EKeys::H,Live&&Point);
        Hold(EKeys::J,Live&&Player.ReadyToAct()&&(Winding?!Release:Begin));
        Hold(EKeys::W,CloseIn);
        Hold(EKeys::S,Live&&!Step&&!CloseIn&&!Winding&&Player.Swing<=0.f&&Gap<R+OtherRadius+R*.5);
        Hold(EKeys::A,Step&&Point);
        Hold(EKeys::D,Step&&!Point);
        Hold(EKeys::LeftShift,Step);
        Hold(EKeys::Z,CloseIn&&Point);
        return;
    }
    if(PlaySlot==0) {
        Key(EKeys::LeftMouseButton,40,61);
        // Release the first meal while several bites remain and let
        // the player move away before the hunt changes stage.
        if(FParse::Param(FCommandLine::Get(),TEXT("StreetSnack"))) {
            Key(EKeys::E,68,112);
            Key(EKeys::W,117,185);
            Axis(EKeys::MouseX,Shot>=114&&Shot<126?-45:0);
            return;
        }
        Key(EKeys::E,68,207);
        Key(EKeys::W,210,270);
        Key(EKeys::SpaceBar,229,262);
        Axis(EKeys::MouseX,Shot>=217&&Shot<236?17:0);
        Axis(EKeys::MouseY,Shot>=220&&Shot<239?4:0);
        return;
    }
    if(FParse::Param(FCommandLine::Get(),TEXT("StreetCable"))) {
        Axis(EKeys::MouseX,Shot>=6&&Shot<26?30:0);
        Axis(EKeys::MouseY,Shot>=6&&Shot<26?20.5:0);
        Key(EKeys::Q,32,104);
        return;
    }
    const bool Traverse=FParse::Param(FCommandLine::Get(),TEXT("StreetTraverse"));
    if(Traverse||FParse::Param(FCommandLine::Get(),TEXT("StreetPendulum"))) {
        Axis(EKeys::MouseX,Shot>=6&&Shot<26?43:Shot>=82&&Shot<100?-13:0);
        Axis(EKeys::MouseY,Shot>=6&&Shot<26?21:Shot>=82&&Shot<100?-18:0);
        Key(EKeys::Q,32,Traverse?190:110);
        Key(Traverse?EKeys::A:EKeys::D,37,Traverse?62:68);
        if(Traverse) {
            Key(EKeys::W,62,81);
            Key(EKeys::D,105,135);
            Key(EKeys::S,145,171);
        } else Key(EKeys::LeftControl,58,123);
        return;
    }
    const bool Crossing=FParse::Param(FCommandLine::Get(),TEXT("StreetCrossing"));
    const bool Kick=Crossing||FParse::Param(FCommandLine::Get(),TEXT("StreetKick"));
    const bool Flank=Kick||FParse::Param(FCommandLine::Get(),TEXT("StreetFlank"));
    if(Flank||FParse::Param(FCommandLine::Get(),TEXT("StreetHang"))) {
        // Release forward pressure, inspect the loaded side in
        // profile, then open the grip and leave the wall.
        // Kick free, look across the avenue and shoot again in flight.
        // No aim correction or direct velocity is supplied by the replay.
        const bool Across=Crossing&&Shot>=112&&Shot<128;
        Axis(EKeys::MouseX,Shot>=6&&Shot<26?43:Shot>=86&&Shot<106?(Flank?14:-21):Across?32:0);
        Axis(EKeys::MouseY,Shot>=6&&Shot<26?21:Shot>=84&&Shot<112?(Flank?-11:-15):Across?10:0);
        Key(EKeys::Q,32,Crossing?118:Kick?173:158);
        if(Crossing) {
            // The routes around the far balconies take different
            // lengths of time. Keep climbing until the camera looks
            // down at the landing and the feet have found the deck.
            const bool Arrived=Shot>152&&View.Pitch<0.&&Player.Plants.Num()>=2;
            for(const auto Button:{EKeys::Q,EKeys::W}) {
                const int Start=Button==EKeys::Q?129:152;
                if(Shot==Start||(Arrived&&PC->IsInputKeyDown(Button)))
                    Key(Button,Start,Shot);
            }
        }
        Key(EKeys::W,62,81);
        Key(EKeys::A,37,62);
        if(Kick) {
            const int Press=Crossing?111:144;
            Key(EKeys::SpaceBar,Press,Press+3);
            // Steer the push into the avenue while the feet still
            // have purchase. Release the stick at takeoff.
            Key(EKeys::A,Press,Press+(Crossing?4:3));
            Key(EKeys::W,Press,Press+4);
        }
        else Key(EKeys::S,158,179);
        return;
    }
    if(FParse::Param(FCommandLine::Get(),TEXT("StreetLeap"))) {
        // Follow the same corner approach, then kick off a loaded
        // diagonal and turn the mouse to follow the flight.
        Axis(EKeys::MouseX,Shot>=6&&Shot<26?43:Shot>=85&&Shot<115?-24:0);
        Axis(EKeys::MouseY,Shot>=6&&Shot<26?21:Shot>=85&&Shot<115?-16:0);
        Key(EKeys::Q,32,104);
        Key(EKeys::W,62,81);
        Key(EKeys::A,37,62);
        Key(EKeys::SpaceBar,80,83);
        Key(EKeys::SpaceBar,96,145);
        return;
    }
    const bool ClimbMaw=FParse::Param(FCommandLine::Get(),TEXT("StreetMawClimb"));
    const bool ClimbStrider=FParse::Param(FCommandLine::Get(),TEXT("StreetStriderClimb"));
    const bool Circuit=FParse::Param(FCommandLine::Get(),TEXT("StreetCircuit"));
    const bool Gait=FParse::Param(FCommandLine::Get(),TEXT("StreetGait"));
    const bool GiantGait=FParse::Param(FCommandLine::Get(),TEXT("StreetGiantGait"));
    if((Circuit&&Shot>220)||Gait||GiantGait) {
        // Follow the roof to its south edge. Cross the street to the
        // market, jump-strike the brick pier, then cut back through the
        // rubble to the traffic mast. Send mouse counts and keys only.
        const V P=Player.Pos();
        const V Coast=P+Flat(Player.Body->GetPhysicsLinearVelocity())*.21;
        V Goal;
        double Yaw,Pitch;
        bool Hit=false,Leap=false,Walk=false,Back=false;
        if(GiantGait) {
            // Brake alongside the eastern kerb, back into the open
            // intersection and shoulder the corner on the turn north.
            const double Cross=CityBlockCm;
            Yaw=0.; Pitch=-16.;
            Walk=Shot<48;
            Back=Shot>=118&&Shot<160;
            if(Walk) Goal=V(Cross+2200.,0.,0.);
            else if(Shot<118) Goal=Coast;
            else if(Back) Goal=V(Cross-1050.,0.,0.);
            else if(Shot<204) Goal=V(Cross+400.,0.,0.);
            else if(Shot<290) {
                Yaw=67.; Pitch=-19.;
                Goal=V(Cross+780.,1780.,0.);
            } else if(Shot<393) {
                Yaw=90.; Pitch=-21.;
                Goal=V(Cross+105.,3180.,0.);
            } else {
                Yaw=118.; Pitch=-17.;
                Goal=V(Cross-530.,4790.,0.);
            }
        } else if(Gait&&Shot<420) {
            // Walk, settle, backpedal under guard, then turn across
            // the west kerb before the full run at the market.
            Yaw=0.; Pitch=-13.;
            Walk=Shot<81||(Shot>=207&&Shot<321);
            Back=Shot>=118&&Shot<176;
            if(Shot<81) Goal=V(650,0,0);
            else if(Shot<118) Goal=Coast;
            else if(Shot<176) Goal=V(-1260,0,0);
            else if(Shot<258) {Goal=V(-1510,699,0); Yaw=95.; Pitch=-23.;}
            else if(Shot<310) {Goal=V(-1930,686,0); Yaw=120.; Pitch=-23.;}
            else if(Shot<353) {Goal=V(-1930,20,0); Yaw=87.; Pitch=-21.;}
            else if(Shot<405) Goal=V(-2300,0,0);
            else Goal=Coast;
        } else if(Shot<280) {
            Goal=V(-2340,1420,0);
            Yaw=180.; Pitch=-16.;
        } else if(Shot<420) {
            Goal=V(-2300,0,0);
            Yaw=Shot<355?-90.:0.; Pitch=Shot<355?-29.:-12.;
            Leap=Shot>=308&&Shot<311;
        } else if(Shot<675) {
            Goal=V(1571,P.X<1100?0:514,0);
            Yaw=Shot<615?0.:90.; Pitch=Shot<615?-12.:29.;
        } else if(Gait&&Shot>=720) {
            // The first jump strike dislodges the brickwork. Walk both
            // ways through its fall line, then exit across the gutter.
            Pitch=-22.;
            Yaw=Shot<806?90.:Shot<975?62.:Shot<1100?110.:Shot<1250?80.:174.;
            Walk=Shot<1170;
            if(Shot<782) Goal=V(1360,325,0);
            else if(Shot<879) Goal=V(1350,710,0);
            else if(Shot<968) Goal=V(1660,690,0);
            else if(Shot<1070) Goal=V(1260,665,0);
            else if(Shot<1140) Goal=V(1430,720,0);
            else if(Shot<1220) Goal=V(1275,90,0);
            else if(Shot<1395) Goal=V(-2050,0,0);
            else Goal=Coast;
        } else if(Shot<1008) {
            const int Elapsed=Shot-675,Beat=Elapsed%67;
            Goal=Elapsed<46?V(1571,514,0):Elapsed<99?V(1890,565,0):V(1710,525,0);
            Yaw=Elapsed<46?90.:(V(1710,830,0)-P).Rotation().Yaw;
            Pitch=29.;
            Leap=Beat>=13&&Beat<16;
            Hit=Beat>=8&&Beat<30;
        } else if(Shot<1110) {
            // Step over the fallen transom, then turn inside the
            // awning at the same pier that took the shoulder blows.
            Goal=Shot<1065?V(1860,770,0):V(1700,740,0);
            Leap=Shot>=1020&&Shot<1023;
            Yaw=45.; Pitch=-29.;
        } else if(Shot<1260) {
            // Pass the hydrant on its street side before leaning
            // across the kerb into the signal mast.
            Goal=P.X>930?V(825,520,0):V(739,712,0);
            Yaw=180.; Pitch=-23.;
        } else {
            Goal=V(-1490,Shot<1310?635:380,0);
            Yaw=180.; Pitch=-14.;
        }
        auto Turn=[](double Angle,double Sensitivity) {
            // The controller has one sample in flight. Feed a quarter
            // of the remaining angle to converge without hunting.
            return FMath::Clamp(FMath::RoundToInt(.25*Rot::NormalizeAxis(Angle)/Sensitivity),-48,48);
        };
        const int Mouse=Turn(Yaw-View.Yaw,Tune.MouseYaw);
        Axis(EKeys::MouseX,Mouse);
        Axis(EKeys::MouseY,Turn(Pitch-View.Pitch,Tune.MousePitch));
        const V Ahead=Rot(0.,View.Yaw+Mouse*Tune.MouseYaw,0.).Vector();
        const V ToGoal=Flat(Goal-Coast);
        if(Gait||GiantGait) {
            Hold(EKeys::Z,Walk);
            Hold(EKeys::K,Back);
        }
        Hold(EKeys::W,(ToGoal|Ahead)>38.);
        Hold(EKeys::S,(ToGoal|Ahead)<-38.);
        Hold(EKeys::A,(ToGoal|(Up^Ahead))<-38.);
        Hold(EKeys::D,(ToGoal|(Up^Ahead))>38.);
        Hold(EKeys::SpaceBar,Leap);
        Hold(EKeys::J,Hit);
        return;
    }
    if(Circuit||ClimbMaw||ClimbStrider||FParse::Param(FCommandLine::Get(),TEXT("StreetLatch"))) {
        if(ClimbMaw||ClimbStrider) {
            Key(ClimbMaw?EKeys::Two:EKeys::Three,1,3);
            if(Shot==74) UE_LOG(LogTemp,Display,TEXT("Climbing form %d"),Player.Form);
        }
        Axis(EKeys::MouseX,Shot>=6&&Shot<26?43:0);
        Axis(EKeys::MouseY,Shot>=6&&Shot<26?21:0);
        Key(EKeys::Q,32,175);
        Key(EKeys::W,62,220);
        Key(EKeys::A,37,62);
        return;
    }
    const bool Corner=FParse::Param(FCommandLine::Get(),TEXT("StreetCorner"));
    Axis(EKeys::MouseX,Shot>=7&&Shot<19?50:Shot>=74&&Shot<86?(Corner?50:100):Shot>=151&&Shot<163?(Corner?50:-50):0);
    Axis(EKeys::MouseY,Shot>=8&&Shot<18?11:Shot>=18&&Shot<28?-11:Shot>=188&&Shot<204?15:Shot>=212&&Shot<228?-15:0);
    Key(EKeys::W,26,64);
    Key(EKeys::SpaceBar,39,42);
    Key(EKeys::W,87,Corner?146:119);
    int Release=122;
    if(Corner) FParse::Value(FCommandLine::Get(),TEXT("StreetRollEnd="),Release);
    Key(EKeys::LeftShift,88,Release);
    // Launch from the rolling approach before the bin sends
    // us into the underside of the steel canopy.
    Key(EKeys::SpaceBar,Corner?91:99,Corner?128:136);
    Key(EKeys::A,162,183);
    Key(EKeys::LeftMouseButton,184,207);
    Key(EKeys::W,220,262);
    Key(EKeys::SpaceBar,231,233);
    Key(EKeys::SpaceBar,240,254);
    Key(EKeys::Tab,267,269);
    Key(EKeys::Tab,279,281);
}
