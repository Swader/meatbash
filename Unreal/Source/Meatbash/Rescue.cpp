#include "Simulation.h"
#include "StreetLens.h"
#include "LimbMotion.h"
#include "Engine/OverlapResult.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsEngine/BodySetup.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "Components/PointLightComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "GameFramework/PlayerController.h"

// Find the two faces directly beneath the load. A ledge at the
// other end of the piece cannot carry this end without a torque.
static FHitResult UnderTread(const FStreet& S,const FCreature& G,
    const FHitResult& Tread,double Margin,TOptional<double>* LevelGap=nullptr)
{
    auto* Rail=Tread.GetComponent();
    V Below=Tread.ImpactPoint;
    Below.Z=Rail->Bounds.GetBox().Min.Z-Margin;
    FHitResult Base;
    if(!Rail->LineTraceComponent(Base,Below,Tread.ImpactPoint,FCollisionQueryParams())||
       Base.bStartPenetrating||Base.ImpactNormal.Z>-.61) return {};
    const V Seat=Base.ImpactPoint;
    const auto Lower=S.Trace(Seat+Up*Margin,Seat-Up*Margin,0.,G.Body,Rail);
    auto* Support=Lower.GetComponent();
    if(!Support||Support==S.Held||Lower.bStartPenetrating||Lower.ImpactNormal.Z<.61) return {};
    V Slip=Rail->GetPhysicsLinearVelocityAtPoint(Seat);
    if(Support->IsSimulatingPhysics()) Slip-=Support->GetPhysicsLinearVelocityAtPoint(Lower.ImpactPoint);
    if(FMath::Square(Slip|Lower.ImpactNormal)>2.*S.Tune.Gravity*Margin) return {};
    if(LevelGap&&Tread.ImpactNormal.Equals(Up)&&Base.ImpactNormal.Equals(-Up)&&Lower.ImpactNormal.Equals(Up))
        *LevelGap=FMath::Max(0.,Seat.Z-Lower.ImpactPoint.Z);
    return Lower;
}

// At a second loose interface even a stationary contact point can
// conceal a rotating slab. Require one continuous solid on each side.
static bool StillCourse(UPrimitiveComponent* Piece)
{
    if(!Piece->GetPhysicsLinearVelocity().IsNearlyZero()||
       !Piece->GetPhysicsAngularVelocityInRadians().IsNearlyZero()) return false;
    const auto* Shape=Piece->GetBodySetup();
    return Shape&&Shape->AggGeom.GetElementCount()==1&&
        Shape->AggGeom.BoxElems.Num()+Shape->AggGeom.ConvexElems.Num()==1;
}

// Resolve the next tread with the physical belly radius. A vertical
// face alone isn't a foothold. There must be a reachable top surface
// and room for the full body to rise on the near side.
static double MeasureStep(const FStreet& S,const FCreature& G,V Root,V Heading)
{
    const double R=G.Radius();
    const V Shin=Root-Up*(.48*R);
    const auto Hit=S.Trace(Shin,Shin+Heading*1.45*R,.245*R,G.Body,S.Held);
    if(!Hit.bBlockingHit||Hit.bStartPenetrating||(Hit.ImpactNormal|Heading)>-.29) return 0.;
    const auto* Part=S.Parts.Find(Hit.GetComponent());
    const auto* Facade=Part?nullptr:S.Buildings.Find(Hit.GetComponent());
    // A juvenile's shin can meet the raised edge of the sidewalk.
    // Use the physical paving instance, with the same lip, headroom
    // and swept belly checks as an intact sill. Broken road is loose.
    // Resolving one impact replaces all rooftop instances. The other
    // fixtures stay bolted until UnseatRoof releases them as loose pieces.
    const bool Fixed=(Facade&&Facade->Contains(Hit.Item))||
        (Part&&S.Sites.IsValidIndex(Part->Site)&&S.Sites[Part->Site].Equipment(*Part))||
        (!Part&&Hit.Item!=INDEX_NONE&&S.IsPavement(Hit.GetComponent()));
    if(!Fixed&&(!Part||Part->Kind!=FPart::Loose)) return 0.;
    const double BearingMass=.39*G.PhysicalMass();
    const bool Light=!Fixed&&Part->ContactMass<BearingMass;
    // Test the lip of a light rail. The normal stride can land entirely
    // behind a narrow flange even though that flange stops the shin.
    const double Margin=FMath::Min(1.,.04*R);
    const V Beyond=(Light||Fixed)?Root+Flat(Hit.ImpactPoint-Root)-Dir(Hit.ImpactNormal)*Margin:
        Root+Heading*(FMath::Max(.72*R,(Hit.ImpactPoint-Root)|Heading)+.27*R);
    // The compressed belly shortens the stride, but a folded knee
    // can still open above it. A 44 cm course just clears the shin of
    // an adult even when its core has drawn down to a 35 cm radius.
    const double Extension=.49*FMath::Max(0.,G.FreeRadius()-R);
    const auto Tread=S.Trace(Beyond+Up*(.57*R+Extension),Beyond-Up*R,.132*R,G.Body,S.Held);
    if(!Tread.bBlockingHit||Tread.bStartPenetrating||Tread.ImpactNormal.Z<.61) return 0.;
    const double Rise=(Tread.ImpactPoint-Root).Z+R;
    if(Rise<.11*R||Rise>1.17*R+Extension) return 0.;
    const auto Ceiling=S.Trace(Root+Up*(.36*R),Root+Up*(Rise+.79*R),.39*R,G.Body,S.Held);
    if(Ceiling.bBlockingHit) return 0.;
    if(Light) {
        // A strip can transmit load to a heavier course directly below
        // the toe. Test both faces at that point. A flying shard or an
        // unsupported overhang cannot provide this step.
        auto* Rail=Hit.GetComponent();
        if(Tread.GetComponent()!=Rail) return 0.;
        auto* Support=UnderTread(S,G,Tread,Margin).GetComponent();
        if(!Support||(Support->IsSimulatingPhysics()&&Support->GetMass()<BearingMass)) return 0.;
    }
    // A fixed sill can carry a foot without a slab directly below.
    // Require that very member beneath the toes, and a clear path for
    // the belly over its edge. Glass in the opening still stops us.
    if(Fixed&&(Hit.GetComponent()!=Tread.GetComponent()||Hit.Item!=Tread.Item)) return 0.;
    if(Extension>0.||Fixed) {
        const auto Headroom=S.Trace(Root,Root+Up*Rise,.95*R,G.Body,S.Held);
        if(Headroom.bBlockingHit) return 0.;
    }
    if(Fixed&&S.Trace(Root+Up*Rise,Beyond+Up*Rise,.95*R,G.Body,S.Held).bBlockingHit) return 0.;
    return Rise;
}

double FStreet::StepRise(const FCreature& G,V Heading) const
{
    return MeasureStep(*this,G,G.Pos(),Heading);
}

// The connected crawl can lift on the far side of the turn, or
// settle to a lower tread. Repeat that route with the full belly
// if the direct chord hit the lip. Never project through the riser.
bool StreetLens::CrawlLedge(const FStreet& S,V From,V To,double Sweep)
{
    const auto& G=S.Player;
    if(To.Z==From.Z) return false;
    V High=From;
    if(To.Z>From.Z) {
        if(!G.UsesPads()||G.Curl||G.Stun) return false;
        High+=Up*MeasureStep(S,G,From,Dir(To-From));
        if(High.Z<To.Z||S.Trace(From,High,Sweep,G.Body).bBlockingHit) return false;
    }
    const V Across(To.X,To.Y,High.Z);
    const double Drop=Across.Z-To.Z,Depth=1.59*G.Radius();
    if(Drop>Depth||S.Trace(High,Across,Sweep,G.Body).bBlockingHit) return false;
    if(Drop>0.&&S.Trace(Across,To,Sweep,G.Body).bBlockingHit) return false;
    const auto Bed=S.Trace(To,To-Up*Depth,Sweep,G.Body);
    return Bed.IsValidBlockingHit()&&Bed.ImpactNormal.Z>=.51&&Drop+Bed.Distance<=Depth;
}

// A charged stroke under a pile jacks up the adjacent courses as well as
// fracturing the slab at contact. Distribute one finite work budget across
// the moving mass. Dense concrete moves less than sheet metal and glass.
// Mass felt by a unit push at a contact. An off-centre strike
// spends part of its work turning the slab about its centre of mass.
double FStreet::PointMass(const FBodyInstance& Body,V At,V Axis)
{
    const auto Basis=Body.GetMassSpaceToWorldSpace();
    const V Lever=Basis.InverseTransformVectorNoScale((At-Basis.GetLocation())^Axis);
    const V Moment=Body.GetBodyInertiaTensor().ComponentMax(V(.001));
    const double Mass=Body.GetBodyMass();
    return Mass/(1.+Mass*(Lever|(Lever/Moment)));
}

double FStreet::Heave(FCreature& G,V Direction,double EffortScale)
{
    const V Root=G.Pos();
    const bool Ram=!Direction.IsZero();
    if(&G==&Player) ShoulderContact={};
    const double Radius=Ram?G.FreeRadius()*.79:G.Radius();
    // Only the first surface along a stroke takes direct work. Chaos
    // transfers the shove to the next course if the two actually meet.
    // A broad slab can contain the shoulder probe. Seat the impulse on
    // its exposed face instead of pushing from inside the slab.
    auto Exposed=[&](UPrimitiveComponent* Piece,V& At,V* Outside=nullptr) {
        const auto Face=Trace(Root,At,0,G.Body);
        if(!Face.bBlockingHit) return true;
        if(Face.GetComponent()!=Piece) return false;
        if(Outside) *Outside=Face.IsValidBlockingHit()?V(Face.ImpactNormal):V::ZeroVector;
        At=Face.ImpactPoint;
        return true;
    };
    const double RamPace=3620.*EffortScale,AfterContact=3030.*EffortScale;
    FHitResult Front;
    UPrimitiveComponent* StruckMount=nullptr;
    bool Loaded=false;
    double Closing=1.;
    if(Ram) {
        const V Forward=(Direction+Up*.04).GetSafeNormal();
        auto Hit=Trace(Root,Root+Forward*(Radius*1.98),G.Radius()*.76,G.Body);
        // The narrow ram can pass a corner that still stops the chest.
        // Test the first body radius at crawl clearance. Keep a direct
        // hit on the same fixture, or a nearer stop along the centre.
        const auto Rim=Trace(Root,Root+Forward*G.Radius(),FMath::Max(1.,G.Radius()-.12),G.Body);
        const auto* Fixture=Parts.Find(Rim.GetComponent());
        V Stroke=Forward;
        const double Into=-(Forward|Rim.Normal);
        if(Rim.IsValidBlockingHit()&&Fixture&&Fixture->Kind==FPart::Prop&&
           FMath::Abs(Rim.Normal.Z)<.58&&Into>UE_KINDA_SMALL_NUMBER&&
           (!Hit.bBlockingHit||(Rim.GetComponent()!=Hit.GetComponent()&&Rim.Distance<Hit.Distance))) {
            Hit=Rim;
            Stroke=-Rim.Normal*Into;
        }
        if(Hit.bBlockingHit) {
            const auto* Stop=Parts.Find(Hit.GetComponent());
            const bool Rigid=!Hit.GetComponent()->IsSimulatingPhysics();
            UE_LOG(LogTemp,Display,TEXT("Ram at %.2f s from %s along %s meets %s at %.1f cm, normal %s"),
                Time,*Root.ToCompactString(),*Direction.ToCompactString(),
                Stop?*Stop->Finish:*GetNameSafe(Hit.GetComponent()),Hit.Distance,*Hit.ImpactNormal.ToCompactString());
            // A living battering ram can hit an upright wall, a parked van
            // or a fixture. Drive into the face and climb a low obstruction.
            if(Hit.ImpactNormal.Z<.58&&(!Stop||Stop->Kind!=FPart::Road)) {
                if(Stop&&Stop->Kind==FPart::Loose&&Stop->Masonry()) Front=Hit;
                else if(Stop&&Stop->Kind==FPart::Prop) {
                    // A fixed mount takes the one fracture share. Reserve
                    // only normal work and don't strike it again as cargo.
                    const double Reserve=Tune.Heave*FMath::Sqrt(RamPace*RamPace-AfterContact*AfterContact);
                    const V Drive=Stroke*FMath::Min(double(Tune.Dodge),Reserve);
                    StruckMount=Hit.GetComponent();
                    Loaded=true;
                    Closing=Drive.Size()/Reserve;
                    Impact(Hit,Drive,.79f*Drive.SizeSquared()/FMath::Square(Tune.Dodge),G.PhysicalMass());
                    if(&G==&Player) {Passage={};FeelAgain=Time;}
                } else Impact(Hit,Forward*Tune.Dodge,.79f,G.PhysicalMass());
                if(Rigid&&Stroke==Forward) G.Body->AddImpulse(Up*337.,NAME_None,true);
            }
        }
    }
    // A broad lintel can bridge the passage even when the centre sweep
    // meets a carton or a shard. Find the face taking the shoulder load.
    // Crack that one member locally before distributing the remaining work.
    if(Ram&&!Loaded) {
        const V ShoulderAt=Root+(Direction+Up*.44)*Radius;
        const V Stroke=(ShoulderAt-Root).GetSafeNormal();
        double Best=0.;
        FHitResult Contact;
        for(auto& [M,Part]:Parts) {
            if(Part.Kind!=FPart::Loose||Part.Outline.Num()<3||Part.Area()<3200.||
                M->Bounds.GetBox().ComputeSquaredDistanceToPoint(ShoulderAt)>Radius*Radius) continue;
            const double Mass=Part.ContactMass;
            if(Mass<G.PhysicalMass()*3.) continue;
            V Point;
            const double Distance=M->GetClosestPointOnCollision(ShoulderAt,Point);
            if(Distance<0.||Distance>=Radius) continue;
            if(Distance<=.01&&M->GetClosestPointOnCollision(Root,Point)<=.01) continue;
            if(Point.Z<Root.Z-.1*Radius||((Point-Root)|Direction)<-.1*Radius) continue;
            const double Score=(1.-Distance/Radius)*FMath::Sqrt(Mass);
            if(Score<=Best) continue;
            // Keep the closest-point normal at an edge. A nearer face on
            // this same piece can intercept the stroke before the edge.
            const V Nearest=Point;
            const V EdgeNormal=((Distance<=.01?Root:ShoulderAt)-Point).GetSafeNormal();
            V Outside=EdgeNormal;
            if(!Exposed(M,Point,&Outside)) continue;
            if(Point.Equals(Nearest,.01)) Outside=EdgeNormal;
            // The sides still take the spreading shove below. Only the
            // closing component drives a crack into an exposed course.
            const double Into=FMath::Min(1.,-(Stroke|Outside));
            if(Into<=UE_KINDA_SMALL_NUMBER||Score*Into<=Best) continue;
            Best=Score*Into;
            Closing=Into;
            Contact.Component=M;
            Contact.ImpactPoint=Point;
            Contact.ImpactNormal=Outside;
        }
        // One shoulder, one strike. A centre sweep can intersect the
        // same course as the shoulder or just clip a small shard first.
        // Leave the other pieces to the distributed shove below.
        if(!Contact.GetComponent()||Contact.GetComponent()==Front.GetComponent()) {
            Contact=Front;
            Closing=1.;
        }
        if(auto* Bearing=Contact.GetComponent()) {
            const auto& Part=Parts.FindChecked(Bearing);
            // The stroke can destroy this part. Keep only the static
            // material label, before debris takes the remaining impulse.
            const TCHAR* StruckName=StreetLens::PartLabel(Part);
            const double Kg=Part.ContactMass;
            if(Part.Masonry()) {
                // Use the ordinary local fracture and fatigue law. The
                // drop in available lift work pays for this contact.
                const double Speed=Tune.Heave*Closing*FMath::Sqrt(RamPace*RamPace-AfterContact*AfterContact);
                Impact(Contact,-Contact.ImpactNormal*Speed,.79f,G.PhysicalMass());
                Loaded=true;
            } else {
                const double Speed=Closing*FMath::Min(570.,1780.*FMath::Sqrt(G.PhysicalMass()/Kg));
                Loaded=BreakLoose(Bearing,Contact,Speed,-Contact.ImpactNormal*(Speed*.23));
            }
            const bool Split=!Parts.Contains(Bearing);
            if(&G==&Player) {
                ShoulderContact={Time,Split,StruckName};
                // This obstacle has just taken the stroke. Don't
                // promise a route until the next crawl sweep sees it.
                Passage={};
                FeelAgain=Time;
            }
            if(Split) {
                UE_LOG(LogTemp,Display,TEXT("Shoulder split %.1f kg obstruction at %.2f s"),Kg,Time);
                Sound(TEXT("spall1"),Contact.ImpactPoint,.81f);
            }
        }
    }
    struct FLift {UPrimitiveComponent* Body;V ImpulsePerSpeed,At;};
    TArray<FLift,TInlineAllocator<24>> Loads;
    double Inertia=0.;
    auto Bear=[&](UPrimitiveComponent* M,V Push,V At) {
        const auto* Rigid=M->GetBodyInstance();
        if(!Rigid||Push.IsNearlyZero()) return;
        const double Kg=PointMass(*Rigid,At,Push.GetSafeNormal());
        Inertia+=Kg*Push.SizeSquared();
        Loads.Add({M,Push*Kg,At});
    };
    const V Axis=Root+(Ram?Direction*.99+Up*.19:Up*1.35)*Radius;
    // A bumper can pin the mantle as firmly as a falling wall. Share
    // the same work with the vehicle and lift at the point of contact,
    // allowing it to roll about the opposite wheel under its own mass.
    for(auto* M:Vehicles) {
        if(!M->IsSimulatingPhysics()||M->Bounds.GetBox().ComputeSquaredDistanceToPoint(Root)>FMath::Square(Radius*2.7)) continue;
        V Contact;
        const double Gap=ClosestBearing(M,Coachwork.Find(M),Root,Contact);
        if(Gap<=0||Gap>Radius*1.75||Contact.Z<Root.Z-Radius*.32) continue;
        V Outside=(Root-Contact).GetSafeNormal();
        if(!Exposed(M,Contact,&Outside)) continue;
        const V Towards=Dir(Contact-Root);
        if(Ram&&(Towards|Direction)<.21) continue;
        const double Influence=1.-FMath::SmoothStep(.64*Radius,Radius*1.75,Gap);
        const V Push=(Up*.89+Towards*(Ram?.49:.25))*Influence;
        if(!Outside.IsZero()&&(Push|Outside)>=0.) continue;
        Bear(M,Push,Contact);
    }
    for(auto& [M,Part]:Parts) {
        if(M==StruckMount||(Part.Kind!=FPart::Loose&&Part.Kind!=FPart::FallingSpan)) continue;
        if(!M->IsSimulatingPhysics()||M->Bounds.GetBox().ComputeSquaredDistanceToPoint(Axis)>FMath::Square(Radius*1.86)) continue;
        V Contact;
        const double Distance=M->GetClosestPointOnCollision(Axis,Contact);
        const double Reach=Radius*(Ram?1.31:1.86);
        if(Distance<0.||Distance>=Reach) continue;
        if(Distance<=.01) Contact=Axis;
        // A ray ending exactly on the closest point can miss its face.
        // Keep the closest-point normal unless a nearer face takes the load.
        V Outside=(Axis-Contact).GetSafeNormal();
        if(!Exposed(M,Contact,&Outside)) continue;
        // A low course can wedge against the shin while the upper
        // chest clears it. Keep the tread beneath the belly grounded.
        const double Height=(Contact.Z-Root.Z)/Radius;
        const double Forward=(Contact-Root)|Direction;
        const bool Shin=Ram&&Forward>.37*Radius&&Height>-.64;
        if(!Shin&&Height<-.19) continue;
        const double Influence=1.-FMath::SmoothStep(.28*Radius,Reach,Distance);
        const V Side=Dir(M->GetComponentLocation()-Root);
        if(Ram&&(Side|Direction)<-.14&&Forward<0.) continue;
        auto StrokeAt=[&](V Flank) {
            if(!Ram) return (Up*.81+Flank*(.98+.51*Distance/Radius))*Influence;
            // Shoulder the rubble aside. An obstruction dead ahead rises
            // while fragments on either flank roll out of the passage.
            const V Across=V::VectorPlaneProject(Flank,Direction);
            // A blow through the centre of a low brick must accelerate
            // it ahead of the shoulder. A high face receives the same
            // work as lift. The two flanks roll out to either side.
            const double Low=1.-FMath::SmoothStep(.01,.94,Height);
            const double Central=FMath::SmoothStep(.04,.81,Forward/Radius);
            const double Through=Low*Central*(1.-.55*Across.SizeSquared());
            return (Up*(.92-.43*Through)+Direction*(.26+1.24*Through)+Across*1.52)*Influence;
        };
        V Push=StrokeAt(Side);
        // The centre can overhang the opposite shoulder. If that stroke
        // pulls on the face, spread from the actual patch. A top surface
        // that still cannot take compression shares none of the work.
        if(!Outside.IsZero()&&(Push|Outside)>=0.) {
            Push=StrokeAt(Dir(Contact-Root));
            if((Push|Outside)>=0.) continue;
        }
        // A heavy span rolls around its bracing edge. Loose bricks
        // absorb most of the lateral velocity.
        if(Ram) Push*=FMath::Clamp(FMath::Sqrt(630./M->GetMass()),.22,1.);
        Bear(M,Push,Contact);
    }
    if(Inertia<=.1) return 0.;
    const double Pace=Ram?RamPace:1340.+3640.*G.Power;
    // Leave the unused tangential share of the work in the shove.
    const double Distributed=Tune.Heave*(Loaded?
        FMath::Sqrt(FMath::Lerp(RamPace*RamPace,AfterContact*AfterContact,Closing*Closing)):Pace);
    const double Speed=FMath::Min(1440.*EffortScale,Distributed*FMath::Sqrt(G.PhysicalMass()/Inertia));
    V LiftImpulse=V::ZeroVector;
    const FLift* LiftSeat=&Loads[0];
    for(const auto& Load:Loads) {
        const V Delivered=Load.ImpulsePerSpeed*Speed;
        LiftImpulse+=Delivered;
        if(Load.ImpulsePerSpeed.SizeSquared()>LiftSeat->ImpulsePerSpeed.SizeSquared()) LiftSeat=&Load;
        Load.Body->AddImpulseAtLocation(Delivered,Load.At);
    }
    if(!Resting.IsEmpty()) LiftGrit(Root,V::Dist(Axis,Root)+Radius*1.86,[&](UPrimitiveComponent* Base) {
        return Loads.ContainsByPredicate([&](const FLift& L){return L.Body==Base;});
    });
    // The speed limit leaves some stroke work unused on light debris.
    // Count point inertia (translation and spin) and the work already
    // spent on the initial fracture. Only the lift raises grit here.
    const double Budget=G.PhysicalMass()*FMath::Square(Tune.Heave*Pace);
    const double LiftWork=Inertia*Speed*Speed;
    const double Reserved=Loaded?Budget-G.PhysicalMass()*FMath::Square(Distributed):0.;
    const double Effort=FMath::Sqrt(FMath::Min(1.,(LiftWork+Reserved)/Budget));
    G.Load=FMath::Max(G.Load,float(Effort));
    const V LiftAxis=LiftImpulse.GetSafeNormal();
    const V Aim=G.Hide?G.Hide->GetComponentQuat().UnrotateVector(LiftAxis):LiftAxis;
    V Site=Up+Aim*.6;
    if(G.Hide&&!G.Pose.IsEmpty()) {
        // The lift direction can point past the rim that took the load.
        // For either stroke, map the strongest exposed contact on the
        // posed muscle back to the undeformed tissue lattice.
        const V Touch=G.Hide->GetComponentTransform().InverseTransformPosition(LiftSeat->At);
        const auto& Scan=LoadScan(G.Anatomy)[0];
        double Closest=DBL_MAX;
        if(Scan.P.Num()==G.Pose.Num()) for(int i=0;i<G.Pose.Num();++i) {
            const double Gap=V::DistSquared(G.Pose[i],Touch);
            if(Gap<Closest&&Scan.PadInfluence(i,false)==0.) {
                Closest=Gap;
                Site=Scan.P[i];
            }
        }
    }
    if(&G==&Player) {
        // Follow the exposed seat that took the greatest impulse. The
        // earlier impact may already have shattered its original panel.
        const V Ray=(LiftSeat->At-Root).GetSafeNormal();
        const auto SeatHit=Trace(Root,LiftSeat->At+Ray*2.,0.,G.Body);
        if(SeatHit.GetComponent()==LiftSeat->Body&&!SeatHit.bStartPenetrating) {
            const auto& FrameOf=LiftSeat->Body->GetComponentTransform();
            ShoulderContact.Bearing=LiftSeat->Body;
            ShoulderContact.Seat=FrameOf.InverseTransformPosition(SeatHit.ImpactPoint);
            ShoulderContact.Normal=FrameOf.InverseTransformVectorNoScale(SeatHit.ImpactNormal);
            ShoulderContact.LoadedAt=Time;
            ShoulderContact.LoadShare=FMath::Sqrt(LiftWork/Budget);
            // Report the overhead bearing itself. A side fragment can
            // spin or slide without lifting anything above the player.
            if(Ram) {
                // A side block can turn around its centre. Measure the
                // actual bearing along the original delivered impulse.
                ShoulderContact.PushAxis=LiftSeat->ImpulsePerSpeed.GetSafeNormal();
                ShoulderContact.PushStart=SeatHit.ImpactPoint|ShoulderContact.PushAxis;
            } else if(SeatHit.ImpactPoint.Z>Root.Z&&SeatHit.ImpactNormal.Z<0.) {
                ShoulderContact.LiftStartZ=SeatHit.ImpactPoint.Z;
            }
            Passage={};
            FeelAgain=Time;
        }
    }
    G.Tissue.Strike(Site,Aim,(Ram?8.:13.)*Effort);
    if(auto* Dust=Plume(LiftSeat->At,Up*316.,168.*FMath::Sqrt(LiftWork/Budget))) {
        Dust->LiftFace=LiftSeat->Body;
        Dust->LiftPoint=LiftSeat->Body->GetComponentTransform().InverseTransformPosition(LiftSeat->At);
    }
    if(&G==&Player) UE_LOG(LogTemp,Display,TEXT("Heaved %d fragments under %.0f kg of effective load at %.2f s, speed %.1f"),Loads.Num(),Inertia,Time,Speed);
    return Inertia;
}

// Push against the nearest face at each bearing. Weight limits
// acceleration, while a thin obstacle can only absorb a small load.
// A press unloads linearly between 26 cm/s and the free opening speed.
// Solve for the force at the end of the step, including the motion
// produced by the same force on both sides of the contact.
static constexpr double BearingForce(double Peak,double Opening,double Gain,double FreeSpeed)
{
    const double Share=(FreeSpeed-Opening)/(FreeSpeed-26.+Peak*Gain);
    return Share<=0.?0.:Share>=1.?Peak:Peak*Share;
}
static_assert(BearingForce(200.,26.,0.,346.)==200.);
static_assert(BearingForce(200.,346.,1.,346.)==0.);
static_assert(BearingForce(320.,26.,1.,346.)==160.);

// Solve the unilateral support together with the shoulder force.
// GroundSpeed includes the available clearance per second, before the
// current ray. A push can consume the gap, never open it through a floor.
static constexpr double BracedForce(double Peak,double Opening,double Gain,double FreeSpeed,
                                    double GroundSpeed,double Cosine,double InverseBody)
{
    const double Free=BearingForce(Peak,Opening,Gain,FreeSpeed);
    if(Cosine==0.||GroundSpeed>=Cosine*Free*InverseBody) return Free;
    return BearingForce(Peak,Opening+Cosine*GroundSpeed,Gain-Cosine*Cosine*InverseBody,FreeSpeed);
}
static_assert(BracedForce(320.,26.,1.,346.,0.,1.,1.)==320.);
static_assert(BracedForce(320.,26.,1.,346.,80.,1.,1.)==240.);
static_assert(BracedForce(320.,26.,1.,346.,200.,1.,1.)==160.);
static_assert(BracedForce(320.,26.,1.,346.,0.,0.,1.)==160.);
static_assert(BracedForce(320.,26.,1.,346.,0.,-1.,1.)==160.);

// A checked blow can continue as a shove. Only a sole behind the
// shoulder can supply it. Follow the struck patch in the moving
// component, but retest the path and the actual point of application.
double FStreet::DriveThrough(FCreature& G,double Grip,float Dt,FVector2D PalmGrip)
{
    auto* Face=G.Receiver.Get();
    if(!G.Connected||!G.DrivingStroke()||!Face||G.FaceResistance<=0.f||
        G.Stun||!G.UsesPads()||G.Plants.IsEmpty()||Grip<=0.||Face==Held) return 0.;
    const auto* Piece=Parts.Find(Face);
    if(!Piece||Piece->Kind!=FPart::Loose||!Face->IsSimulatingPhysics()) return 0.;
    const V Root=G.Pos();
    const double R=G.Radius(),Width=R*G.StrikePad(G.Power);
    auto WithinStroke=[&](V At) {
        const V Offset=At-G.ImpactSeat;
        return (Offset|G.Strike)<=.49*Width&&V::VectorPlaneProject(Offset,G.Strike).Size()<=.39*Width&&
            ((At-Root)|G.Strike)>=.31*R&&V::Dist(At,Root)<=G.RetractFrom.Size()+Width*.19;
    };
    V Seat=Face->GetComponentTransform().TransformPosition(G.ContactLocal);
    FHitResult Patch;
    if(WithinStroke(Seat)) Patch=Trace(Root,Seat+G.Strike*(Width*.12),Width,G.Body);
    if(Patch.GetComponent()!=Face||Patch.bStartPenetrating||V::Dist(Patch.Location,Seat)>Width*.22) {
        // A struck chip can fly off a second stone already against the
        // crawling hand. Follow pressure only as far as the actual wrist.
        if(G.Squeeze<=0.f||G.Strike.Z>.8) return 0.;
        const V Wrist=Root+G.RetractFrom;
        Patch=Trace(Root,Wrist,Width,G.Body);
        auto* Next=Patch.GetComponent();
        if(!Patch.IsValidBlockingHit()||!Next||Next==Face||Next==Held||
            !WithinStroke(Patch.Location)||V::Dist(Patch.Location,Wrist)>Width*.22) return 0.;
        Piece=Parts.Find(Next);
        if(!Piece||Piece->Kind!=FPart::Loose||!Next->IsSimulatingPhysics()) return 0.;
        Face=Next;
        Seat=Patch.Location;
    }
    const V Slip=Seat-G.ImpactSeat;
    const V Normal=-Patch.ImpactNormal;
    if((Normal|G.Strike)<.25) return 0.;
    const V Axis=(Normal+G.Strike+Up*.44).GetSafeNormal();
    const V Speed=G.Body->GetPhysicsLinearVelocity();
    const V Surface=Face->GetPhysicsLinearVelocityAtPoint(Patch.ImpactPoint);
    if(Face!=G.Receiver.Get()&&((Surface-Speed)|Normal)>0.) return 0.;
    const double Opening=(Surface-Speed)|Axis;
    if(Opening>=Tune.PressRelease) return 0.;
    const double Tail=1.-FMath::SmoothStep(.035,.076,double(G.ContactTime-G.Swing));
    if(Tail<=0.) return 0.;
    const double Share=G.Body->GetMass()/G.Plants.Num();
    double Offer=0.;
    TArray<double,TInlineAllocator<6>> Capacity;
    for(const auto& Leg:G.Plants) {
        auto* Floor=Leg.Floor.Get();
        double Available=0.;
        if(Floor&&Floor!=Face&&Leg.Index>=6&&Leg.Index<10) {
            const double Behind=FMath::SmoothStep(.0,.56,((Root-Leg.Point)|G.Strike)/R);
            const double Support=G.Support(Leg,Speed);
            const double FootKg=Floor->IsSimulatingPhysics()?FMath::Min(Share,double(Floor->GetMass())):Share;
            Available=Behind*FootKg*G.PlantShare(Leg.Index)*FMath::Min(2.84*Support,3890.);
            // Pull only from a distinct, loaded forepaw. Keep the
            // reaction inside its remaining friction even at full power.
            if(!Behind&&Leg.Index<8&&Support>0.&&(Axis|Leg.Normal)>=0.)
                Available=PalmGrip[Leg.Index-6]/FMath::Max(1.,G.Power*Tail*Grip*Tune.Strike);
        }
        Capacity.Add(Available);
        Offer+=Available;
    }
    const auto* Rigid=Face->GetBodyInstance();
    if(Offer<=0.||!Rigid) return 0.;
    const double ContactKg=PointMass(*Rigid,Patch.ImpactPoint,Axis);
    if(ContactKg<=0.) return 0.;
    const double Gain=Dt/ContactKg;
    const double Peak=Offer*G.Power*Tail*Grip*Tune.Strike;
    const double Force=BearingForce(Peak,Opening,Gain,Tune.PressRelease);
    if(Force<=0.) return 0.;
    if(Face!=G.Receiver.Get()) {
        G.Receiver=Face;
        G.ContactLocal=Face->GetComponentTransform().InverseTransformPosition(Seat);
    }
    for(int i=0;i<G.Plants.Num();++i) if(Capacity[i]>0.) {
        const auto& Leg=G.Plants[i];
        const V Reaction=Axis*(Force*Capacity[i]/Offer);
        if(Leg.Floor->IsSimulatingPhysics()) Leg.Floor->AddForceAtLocation(-Reaction,Leg.Point);
        G.Body->AddForceAtLocation(Reaction,Leg.Point);
        if(Review&&Demolition&& &G==&Player)
            UE_LOG(LogTemp,Display,TEXT("Planted shove %.3f pad %d %.1f N against %s %.1f kg patch %.2f cm opening %.1f cm/s"),
                Time,Leg.Index,Reaction.Size()*.01,*Piece->Finish,Face->GetMass(),Slip|G.Strike,Opening);
    }
    Face->AddForceAtLocation(Axis*Force,Patch.ImpactPoint);
    G.Body->AddForceAtLocation(-Axis*Force,Patch.ImpactPoint);
    return FMath::Min(1.,Force/(G.PhysicalMass()*Tune.Gravity));
}

FStreet::FCrawlBrace FStreet::PressAgainstPile(FCreature& G,V Heading,float Dt,const FHitResult& Ground,double RisePush)
{
    const V Root=G.Pos();
    const V Axis=Dir(G.Facing), Side=Up^Axis;
    const double R=G.Radius(),Free=G.FreeRadius();
    const double Pulse=.71+.29*FMath::Sin(Time*12.);
    const double Reach=Free*(.83+.24*Pulse);
    // The volume solver can slide muscle into a free recess. When that
    // fails, the remaining compression bears on each contacting face.
    // Share that pressure by solid angle, independent of how finely the
    // roof is fractured. A stone already moving away unloads its patch.
    const double Deficit=G.LostVolume;
    // Pressure starts as soon as the mantle loses usable volume.
    // The same missing volume produces more stress as the remaining
    // cavity closes. A loose stone still limits the delivered force.
    const double Strain=FMath::Max(0.,Deficit-.032)/FMath::Max(.32,1.-Deficit);
    const double Effort=G.PhysicalMass()*3520.*Pulse*G.Squeeze;
    const double Bulk=G.PhysicalMass()*61800.*Tune.TissuePressure*Strain;
    struct FStone {
        UPrimitiveComponent* Body;
        FTransform Basis;
        V InverseMoment;
        double Mass,Sum=0.;
        V Linear=V::ZeroVector,Angular=V::ZeroVector;
    };
    struct FLoad {
        int32 Stone;
        V Push,At,Lever;
        double Peak,Opening,Gain;
        double Force=0.;
    };
    TArray<FStone,TInlineAllocator<16>> Stones;
    TArray<FLoad,TInlineAllocator<32>> Loads;
    const double BodyKg=G.Body->GetMass();
    const V Speed=G.Body->GetPhysicsLinearVelocity();
    V Recoil=V::ZeroVector;
    double Total=0.;
    const int Count=FCreature::Sectors*2;
    for(int k=0;k<Count;k++) {
        const double Phi=k*2.39996323;
        const double Z=(k+.5)*1.24/Count-.24;
        const V Ray=(Axis*FMath::Cos(Phi)+Side*FMath::Sin(Phi))*FMath::Sqrt(1.-Z*Z)+Up*Z;
        const double Tip=.146*R;
        const auto Hit=Trace(Root,Root+Ray*Reach,Tip,G.Body);
        if(!Hit.bBlockingHit||Hit.bStartPenetrating) continue;
        auto* Obstacle=Hit.GetComponent();
        const auto* Part=Parts.Find(Obstacle);
        if(!Part||!Obstacle->IsSimulatingPhysics()) continue;
        // A severed leg trapped under the chest shares the pressure.
        // Once the jaw has taken its weight Eat owns that force pair.
        if(Part->Kind!=FPart::Loose&&Part->Kind!=FPart::FallingSpan&&
            !(Part->DetachedLeg()&&Obstacle!=G.Grip.Get())) continue;
        const V Normal=-Hit.ImpactNormal;
        const double Cosine=FMath::Max(.16,Ray|Normal);
        const double Gap=FMath::Max(.73*R,Hit.Distance+Tip/Cosine);
        if(Gap>=Reach) continue;
        const V Surface=Obstacle->GetPhysicsLinearVelocityAtPoint(Hit.ImpactPoint);
        const double FacingWall=FMath::Max(0.,Heading|Ray);
        const double Depth=1.-Gap/Reach;
        // Equal solid angles do not carry equal forces. A sample at
        // distance d covers d^2 dOmega / cos(theta) of the actual face.
        // Deficit is already a volume strain. Multiplying it again by
        // penetration made a broad bearing carry almost no load.
        const double Area=2.*PI*1.24*FMath::Square(Gap/Free)/Cosine;
        const double Pressure=(Depth*(.74+.69*FacingWall)*Effort+
            FMath::SmoothStep(.0,.21,Depth)*Bulk*Area)/Count;
        const V Push=(Ray*.32+Normal*.68+Up*(.22*Pulse)).GetSafeNormal();
        // A fast approach transmits a short extra impulse before the
        // skin slides around the corner. A receding stone unloads.
        const double Closing=FMath::Clamp((Speed-Surface)|Normal,0.,490.);
        const double Inertia=G.PhysicalMass()*Closing*Depth*18./Count;
        const double Load=Pressure+Inertia;
        if(Load<=0.) continue;
        int32 Index=Stones.IndexOfByPredicate([&](const FStone& Stone){return Stone.Body==Obstacle;});
        if(Index==INDEX_NONE) {
            const auto* Rigid=Obstacle->GetBodyInstance();
            if(!Rigid) continue;
            const V Moment=Rigid->GetBodyInertiaTensor().ComponentMax(V(.001));
            Index=Stones.Add({Obstacle,Rigid->GetMassSpaceToWorldSpace(),V::OneVector/Moment,Obstacle->GetMass()});
        }
        FStone& Stone=Stones[Index];
        const V Torque=(Hit.ImpactPoint-Stone.Basis.GetLocation())^Push;
        const V Lever=Stone.Basis.InverseTransformVectorNoScale(Torque);
        const double Gain=Dt*(1./Stone.Mass+1./BodyKg+(Lever|(Stone.InverseMoment*Lever)));
        Stone.Sum+=Load;
        Loads.Add({Index,Push,Hit.ImpactPoint,Lever,Load,(Surface-Speed)|Push,Gain});
    }
    // The patches exchange momentum through the moving torso and each
    // slab's centre and principal axes. Alternate sweep direction to
    // avoid favouring the first ray on a broad panel. Only submit the
    // converged loads to Chaos, once, at their real contact points.
    // Account for pavement reacting against the lower core. A moving
    // floor needs its own inertia, so never pin a loose slab here.
    const bool Fixed=Ground.bBlockingHit&&!Ground.bStartPenetrating&&Ground.ImpactNormal.Z>.5&&
        Ground.GetComponent()&&!Ground.GetComponent()->IsSimulatingPhysics();
    // A loose layer can carry compression into the pavement. Only a
    // fixed tread beneath the pads earns the extra shear from bracing.
    FCrawlBrace PileTread;
    double CourseGap=0.;
    if(Ground.IsValidBlockingHit()&&Ground.ImpactNormal.Z>.61&&!Fixed&&Ground.GetComponent()!=Held&&
       ((Root-Ground.ImpactPoint)|Ground.ImpactNormal)<=R+.12) {
        const auto* Layer=Parts.Find(Ground.GetComponent());
        if(Layer&&Layer->Kind==FPart::Loose&&Ground.GetComponent()->IsPhysicsCollisionEnabled()) {
            TOptional<double> FirstGap;
            const auto Bed=UnderTread(*this,G,Ground,.12,&FirstGap);
            auto* Base=Bed.GetComponent();
            if(Base&&Base->IsPhysicsCollisionEnabled()) {
                if(!Base->IsSimulatingPhysics()) PileTread.BedNormal=Bed.ImpactNormal;
                else if(FirstGap.IsSet()) {
                    // Both joints must bear on the same vertical line.
                    // Share the contact allowance across the entire stack.
                    const auto* Lower=Parts.Find(Base);
                    if(Lower&&Lower->Kind==FPart::Loose&&StillCourse(Base)&&StillCourse(Ground.GetComponent())) {
                        TOptional<double> SecondGap;
                        const auto Floor=UnderTread(*this,G,Bed,.12,&SecondGap);
                        auto* Footing=Floor.GetComponent();
                        if(SecondGap.IsSet()&&Footing&&Footing->IsPhysicsCollisionEnabled()&&
                           !Footing->IsSimulatingPhysics()&&Footing->GetComponentVelocity().IsNearlyZero()&&
                           FMath::Max(0.,Root.Z-Ground.ImpactPoint.Z-R)+*FirstGap+*SecondGap<=.12) {
                            PileTread.BedNormal=Up;
                            CourseGap=*FirstGap+*SecondGap;
                        }
                    }
                }
            }
        }
    }
    const V Support=Fixed?V(Ground.ImpactNormal):PileTread.BedNormal;
    const double Gap=Support.IsZero()?0.:FMath::Max(0.,((Root-Ground.ImpactPoint)|Support)-R);
    const double Clearance=(Gap+CourseGap)/FMath::Max(.0001,double(Dt));
    const double InverseBody=Dt/BodyKg;
    // The compressed belly slides on mucus. A planted pad transmits
    // extra shear when a roof bears down on it. Only a fixed tread can
    // resist that part of the recoil without moving. A loose brick
    // already takes its equal and opposite force in the step solver.
    const V Forward=V::VectorPlaneProject(Heading,Support).GetSafeNormal();
    double Bearing=0.;
    V FootCentre=V::ZeroVector;
    if(Fixed&&!G.Stun&&!Forward.IsNearlyZero()) for(const auto& Leg:G.Plants) {
        auto* Tread=Leg.Floor.Get();
        if(!Tread||Tread->IsSimulatingPhysics()||(Leg.Normal|Support)<.61) continue;
        // Count the same active extension as the step solver on a
        // seated pad. It weights the share of the roof reaction only.
        // The leg still supplies its normal force once, in Move.
        double Pressure=G.Support(Leg,Speed);
        if(RisePush>0.&&G.UsesPads()&&!G.Curl&&Leg.Index>=6&&Leg.Index<10&&
           (G.SupportMask&(1<<Leg.Index))&&!(G.Severed&(1<<(Leg.Index-6)))) {
            const auto& Heel=G.Pads[Leg.Index-6];
            const double Height=(Root.Z-Leg.Point.Z)/R;
            if(!Heel.StepTime&&Heel.Support.Get()==Tread&&Heel.Instance==Leg.Instance&&Height<1.44)
                Pressure+=Leg.ExtensionLoad(RisePush,Height);
        }
        const double Weight=Pressure*G.PlantShare(Leg.Index);
        Bearing+=Weight;
        FootCentre+=Leg.Point*Weight;
    }
    const double WetFriction=FMath::Lerp(Tune.DryGrip,Tune.WetGrip,Wet);
    const double Shear=FMath::Max(0.,WetFriction-Mucus->Friction)*
        FMath::Min(1.,Bearing/(Tune.Gravity*FMath::Max(1,G.Plants.Num())))*
        FMath::Min(1.,Heading.Size2D());
    double Hold=0.;
    V BodyChange=V::ZeroVector;
    auto AddedBearing=[&] {
        return FMath::Max(0.,-(BodyChange|Support)-FMath::Max(0.,(Speed|Support)+Clearance));
    };
    for(int Pass=0;Pass<8;++Pass) {
        double Correction=0.;
        for(int i=0;i<Loads.Num();i++) {
            FLoad& Load=Loads[(Pass&1)?Loads.Num()-1-i:i];
            auto& Stone=Stones[Load.Stone];
            const double Peak=Load.Peak*FMath::Min(1.,Stone.Mass*2660./Stone.Sum);
            const double Opening=Load.Opening+((Stone.Linear-BodyChange)|Load.Push)+
                (Stone.Angular|Load.Lever)-Load.Force*Load.Gain;
            const double Cosine=Support|Load.Push;
            const double GroundSpeed=Clearance+((Speed+BodyChange)|Support)+Cosine*Load.Force*InverseBody;
            const double Next=BracedForce(Peak,Opening,Load.Gain,Tune.PressRelease,GroundSpeed,Cosine,InverseBody);
            const double Change=Next-Load.Force;
            Correction=FMath::Max(Correction,FMath::Abs(Change)*Load.Gain);
            const V Delta=Load.Push*(Change*Dt);
            Stone.Linear+=Delta/Stone.Mass;
            Stone.Angular+=Load.Lever*Stone.InverseMoment*(Change*Dt);
            BodyChange-=Delta/BodyKg;
            Load.Force=Next;
        }
        // Resolve the friction cone against only the added load at
        // the floor. A pad can arrest recoil, never propel the core
        // through a free opening or add speed to an unopposed stride.
        if(Shear>0.) {
            const double Down=AddedBearing();
            // Brake the actual slip against this fixed tread, including
            // retreat carried over from a previous pressure stroke.
            const double Into=FMath::Max(0.,Hold-((Speed+BodyChange)|Forward));
            const double Next=FMath::Min(Into,Shear*Down);
            Correction=FMath::Max(Correction,FMath::Abs(Next-Hold));
            BodyChange+=Forward*(Next-Hold);
            Hold=Next;
        }
        if(Correction<.05) break;
    }
    if(Hold>0.) {
        const V Hip=Root+Flat(FootCentre/Bearing-Root).GetClampedToMaxSize(R*.47);
        G.Body->AddForceAtLocation(Forward*(Hold/InverseBody),Hip);
        if(Review&&Demolition&& &G==&Player&&Frame%4==0)
            UE_LOG(LogTemp,Display,TEXT("Crawl brace %.3f shear %.3f resisting %.1f N"),
                Time,Shear,.01*Hold/InverseBody);
    }
    for(const auto& Load:Loads) {
        if(Load.Force<=0.) continue;
        const V Force=Load.Push*Load.Force;
        Stones[Load.Stone].Body->AddForceAtLocation(Force,Load.At);
        Recoil-=Force;
        Total+=Force.Size();
    }
    // Report the predicted motion after support. Chaos supplies that
    // reaction at the actual floor contact, so submit only muscle force.
    if(Review&&Demolition&& &G==&Player&&Frame%4==0) {
        const double Blocked=FMath::Max(0.,-((Speed+BodyChange)|Support)-Clearance);
        UE_LOG(LogTemp,Display,TEXT("Pile push %.2f loss %.3f kN %.2f up %.2f delta %.2f ground %.2f free %.2f"),
            Time,Deficit,Total*.00001,-Recoil.Z*.00001,(BodyChange+Support*Blocked).Size(),Blocked,BodyChange.Size());
    }
    G.Body->AddForce(Recoil);
    // Each slab's solved change of momentum is the impulse borne by
    // that side of the mantle. Opposing loads still compress the skin
    // even when the centre of mass does not move.
    if(G.Hide) {
        const FQuat FrameRotation=G.Hide->GetComponentQuat();
        for(const auto& Stone:Stones) {
            const V Impulse=Stone.Linear*Stone.Mass;
            const double Rate=Impulse.Size()/(BodyKg*Free);
            if(Rate<=UE_SMALL_NUMBER) continue;
            const V AxisLocal=FrameRotation.UnrotateVector(Impulse.GetSafeNormal());
            G.Tissue.Strike(Up+AxisLocal*.75,AxisLocal,Rate);
        }
    }
    G.Pressure=FMath::Max(G.Pressure,float(FMath::Min(.8,Recoil.Size()/(G.PhysicalMass()*890.))));
    // Return the wet tread shear still available to the belly. A roof
    // can press a submerged animal onto the pavement. Count only the
    // added bearing at that fixed contact, after the pads have braced
    // and Chaos has taken the passive friction of the slippery skin.
    if(!Fixed||G.Stun||Forward.IsNearlyZero()||InverseBody<=0.) return PileTread;
    const double RemainingGrip=FMath::Max(0.,FMath::Min(WetFriction,double(Tune.WetGrip))-Mucus->Friction);
    PileTread.WetReserve=FMath::Max(.0,RemainingGrip*AddedBearing()-Hold)/InverseBody;
    return PileTread;
}

// A shoulder can jam before the ceiling reaches the back. Require a
// real obstruction on this bearing and a continuous path for the
// contracted core. The movement solver still has to push through it.
bool FStreet::NarrowOpening(const FCreature& G,V Heading) const
{
    if(Heading.IsNearlyZero()) return false;
    const V Root=G.Pos();
    const double R=G.Radius(),Full=G.FreeRadius();
    const V Ray=Dir(Heading);
    const V Upright=Root+Up*(Full-R);
    const auto Stop=Trace(Upright,Upright+Ray*(1.35*Full),.95*Full,G.Body,Held);
    if(!Stop.bBlockingHit||Stop.bStartPenetrating||(Stop.ImpactNormal|Ray)>-.17) return false;
    const auto* Block=Parts.Find(Stop.GetComponent());
    if(!Block||(Block->Kind!=FPart::Loose&&Block->Kind!=FPart::FallingSpan)||
       Block->ContactMass<.39*G.PhysicalMass()) return false;
    const auto Floor=Trace(Root,Root-Up*(R+.23*Full),.16*R,G.Body,Held);
    if(!Floor.bBlockingHit||Floor.bStartPenetrating||Floor.ImpactNormal.Z<.61) return false;
    const double Slim=.41*Full;
    const V Low=Floor.ImpactPoint+Up*(Slim+.03*Full);
    const V Beyond=Low+Ray*(2.15*Full);
    if(Trace(Root,Low,Slim,G.Body,Held).bBlockingHit||
       Trace(Low,Beyond,Slim,G.Body,Held).bBlockingHit) return false;
    const auto Landing=Trace(Beyond,Beyond-Up*(1.46*Slim),.2*Slim,G.Body,Held);
    return Landing.bBlockingHit&&!Landing.bStartPenetrating&&Landing.ImpactNormal.Z>.51;
}

// Report a short traversable gap, never a promise that an entire
// route through a moving pile is clear. Use the same upright sphere
// and rise as SqueezeThrough. The player retains steering control.
// Use the same tread, roof and standing stride when drawing an
// opening after the physics step as when first finding the passage.
struct FCrawlSpace
{
    const FStreet& S;
    const FCreature& G;
    const V Intended;
    const V Root=G.Pos();
    const double R=G.Radius(),Full=G.FreeRadius();
    FCollisionQueryParams Query;
    const FCollisionShape Probe=FCollisionShape::MakeSphere(R*.95);
    const FCollisionShape Upright=FCollisionShape::MakeSphere(FMath::Max(1.,Full-2.));
    FCrawlSpace(const FStreet& Street,const FCreature& Actor,V Direction) :
        S(Street),G(Actor),Intended(Direction) { Query.AddIgnoredComponent(G.Body); }
    // A horizontal probe can continue in midair over the end of a sill.
    // Reacquire the belly on the first walkable surface below the lane.
    bool Tread(V& At,double Depth,FHitResult& Landing) const {
        if(!S.World->SweepSingleByChannel(Landing,At,At-Up*Depth,FQuat::Identity,
            ECC_Visibility,Probe,Query)||Landing.bStartPenetrating||Landing.ImpactNormal.Z<.51) return false;
        At-=Up*FMath::Max(0.,double(Landing.Distance)-.05*R);
        return true;
    }
    bool RestOnTread(V At,V& Centre) const {
        V High=At+Up*(Full-R);
        // A shrinking core can still be at the height of the last full
        // stride. Include the same 18 cm of tread reach used by Move.
        FHitResult Floor;
        if(!Tread(At,FStreet::FPassage::StandingDepth(R,Full,Probe.GetSphereRadius()),Floor)) return false;
        Centre=At+Up*(Full-R);
        const V N=Floor.ImpactNormal;
        const double Seat=(Centre-Floor.ImpactPoint)|N;
        if(Full>R&&N.Z>.61&&Seat<Upright.GetSphereRadius()) {
            // A vertical lift gains N.Z of normal clearance per cm.
            // Verify that the larger sphere still rests on this same
            // finite tread, not an extrapolation past its upper edge.
            const V Raised=Centre+Up*((Full-Seat)/N.Z);
            FHitResult Contact;
            if(!S.World->SweepSingleByChannel(Contact,Raised,Centre,FQuat::Identity,ECC_Visibility,Upright,Query)||
               !Contact.IsValidBlockingHit()||Contact.GetComponent()!=Floor.GetComponent()||
               Contact.Item!=Floor.Item||(Contact.ImpactNormal|N)<.999) return false;
            // Lifting along the normal encloses the planted core.
            // Sweeping that volume to the vertical lift covers the
            // intermediate sizes and catches a lip beside the shoulder.
            if(S.World->SweepTestByChannel(At+N*(Full-R),Raised,FQuat::Identity,ECC_Visibility,Upright,Query))
                return false;
            Centre=Raised;
            High.Z=FMath::Max(High.Z,Centre.Z);
        }
        if(S.World->OverlapBlockingTestByChannel(High,FQuat::Identity,ECC_Visibility,Upright,Query)||
           S.OverburdenAt(G,High,Full)) return false;
        if(Centre.Equals(High,.01)) return true;
        // Don't skip a lower edge or the load on a settling shoulder.
        return !S.World->SweepTestByChannel(High,Centre,FQuat::Identity,ECC_Visibility,Upright,Query)&&
            !S.OverburdenAt(G,Centre,Full);
    }
    bool ClearStride(V Centre,V Step) const {
        V End;
        return !S.World->SweepTestByChannel(Centre,Centre+Step,FQuat::Identity,ECC_Visibility,Upright,Query)&&
            RestOnTread(Centre+Step-Up*(Full-R),End);
    }
    const double UprightStep=.86*Full;
    bool Headroom(V At,V* Rest=nullptr,V* Walk=nullptr) const {
        V Centre;
        if(!RestOnTread(At,Centre)) return false;
        if(Rest) *Rest=Centre;
        // A pocket below a bridging floor may admit one standing stride
        // but the next joist traps the shoulders again. Probe above the
        // pocket before advertising it as a place to leave the crawl.
        // Use the same height above the tread during re-expansion.
        const double ProbeRise=FMath::Max(At.Z+Full-R-Centre.Z,0.);
        const auto Above=S.Trace(Centre,Centre+Up*(ProbeRise+3.24*Full),Full*.168,G.Body);
        if(const auto* Roof=S.Parts.Find(Above.GetComponent());Roof&&
           (Roof->Kind==FPart::Loose||Roof->Kind==FPart::FallingSpan)) return false;
        // A pocket can fit the expanded core yet pin it again before
        // it takes a step. Require a clear way out at standing height.
        for(double Angle:{0.,45.,-45.,90.,-90.}) {
            const V Step=Intended.RotateAngleAxis(Angle,Up)*UprightStep;
            if(Walk&&!Walk->IsZero()&&!Walk->Equals(Step,.01)) continue;
            // A pocket behind us may allow a turn but still send the
            // next step back into the tunnel. Keep it as a possible
            // bend. Only mark an exit when the first upright stride
            // can regain the ground given up by moving backwards.
            if(((At+Step-Root)|Intended)<-UE_KINDA_SMALL_NUMBER) continue;
            if(ClearStride(Centre,Step)) {
                if(Walk) *Walk=Step;
                return true;
            }
        }
        return false;
    }
};

double FStreet::FPassage::CrawlDepth(const FStreet& S,const FCreature& G,double Sweep)
{
    // During compression the centre can still be a full stride above
    // the floor. Permit that same tread height along the crawl, without
    // treating the missing radius as extra drop once the belly settles.
    const double R=G.Radius(),Reach=1.59*R;
    const double Limit=StandingDepth(R,G.FreeRadius(),Sweep);
    if(Limit<=Reach) return Reach;
    const V Root=G.Pos();
    const auto Bed=S.Trace(Root,Root-Up*Limit,Sweep,G.Body);
    if(!Bed.IsValidBlockingHit()||Bed.ImpactNormal.Z<.51) return Reach;
    return FMath::Clamp(double(Bed.Distance)+.05*R,Reach,Limit);
}

bool FStreet::FPassage::CanStand(const FStreet& S) const
{
    if(!RoomHere||Narrow||CheckedRadius<=0.) return false;
    const V Now=S.Player.Pos();
    // Keep the original travel and bearing limits as the core grows.
    // Even inside them a moving shoulder or another falling beam can
    // close the standing pocket between the route scan and the HUD.
    if(!Covers(Now,FMath::Min(CheckedRadius,double(S.Player.Radius())))) return false;
    return FCrawlSpace(S,S.Player,Intent).Headroom(Now);
}

void FStreet::RefreshPassage(V Direction)
{
    auto Next=FindPassage(Player,Direction,Passage.Heading);
    const double R=Player.Radius();
    // The survey samples standing room beyond a full crawl stroke.
    // On the last short approach, recheck the original tread, the
    // shoulder clearance and the same upright stride before losing it.
    if(!Next.RoomHere&&!Next.RoomAhead&&Passage.RoomAhead&&Passage.CrawlTurn.IsZero()&&
       (Passage.Intent|Direction)>.99&&Passage.CanRedraw(*this)&&Passage.CrawlPoint(*this).IsSet()) {
        const V To=Passage.Waypoint()-Next.From;
        Next.Heading=Dir(To);
        Next.Reach=To.Size2D();
        Next.Elevation=To.Z;
        Next.RoomAhead=true;
        Next.StandStep=Passage.StandStep;
        Next.Intent=Passage.Intent;
        Next.ThroughCrawl=false;
        Next.CrawlTurn=V::ZeroVector;
    }
    if(!Next.RoomHere&&!Next.ShowLane(R)&&Next.Reach>1.16*R&&Next.Elevation==0.&&
       Passage.ShowLane(R)&&!Passage.RoomHere&&!Passage.RoomAhead&&!Passage.ThroughCrawl&&
       Passage.Elevation==0.&&(Passage.Intent|Direction)>.99&&(Passage.Heading|Next.Heading)>.98) {
        const V To=Passage.Waypoint()-Next.From;
        // Don't move the end of the stroke as each scan gets shorter.
        // CrawlPoint repeats the full-body sweep and the floor check.
        if((To|Next.Heading)<=Next.Reach+.05*R&&Passage.CanRedraw(*this)&&
           StreetLens::CrawlPoint(*this).IsSet()) Next.LastTread=Passage.Waypoint();
    }
    Passage=Next;
    FeelAgain=Time+(Passage.RoomAhead?.13:.158);
}

bool FStreet::FPassage::CanRedraw(const FStreet& S) const
{
    const double Radius=S.Player.Radius();
    if(RoomHere||!FMath::IsNearlyEqual(Radius,CheckedRadius,.01)||!Covers(From,Radius)) return false;
    const V To=Waypoint()-S.Player.Pos();
    if((To|Heading)>=Reach||(Dir(To)|Heading)<.99) return false;
    // The short approach to a bend relies on its connected next
    // stroke. CrawlPoint rechecks both sweeps and both landings.
    if(!CrawlTurn.IsZero())
        return ThroughCrawl&&!RoomAhead&&!Intent.IsNearlyZero()&&To.Size2D()<Reach;
    // Travel alone can expire a low lane before the next scan.
    // CrawlPoint still sweeps the full belly and checks the tread.
    if(!RoomAhead) return !ThroughCrawl&&Elevation==0.&&To.Size2D()>1.16*Radius;
    if(StandStep.IsZero()) return false;
    V Walk=StandStep;
    return FCrawlSpace(S,S.Player,Intent).Headroom(Waypoint(),nullptr,&Walk);
}

FStreet::FPassage FStreet::FindPassage(const FCreature& G,V Intended,V Prior) const
{
    const FCrawlSpace Space(*this,G,Intended);
    const V Root=Space.Root;
    const double R=Space.R,Full=Space.Full,UprightStep=Space.UprightStep;
    const double Range=R*5.25,StandSpacing=R*.48;
    const auto& Query=Space.Query;
    const auto& Probe=Space.Probe;
    FPassage Gap;
    Gap.From=Root;
    Gap.CheckedRadius=R;
    Gap.Intent=Intended;
    // A lateral blow can pinch the route too. Watch the moving
    // contact for the same span as the camera follows the reaction.
    if(&G==&Player) {
        FHitResult SeatHit;
        if(ShoulderContact.Follow(Time,Root,Full,SeatHit)>0.) {
            Gap.Bearing=ShoulderContact.Bearing;
            Gap.LocalSeat=ShoulderContact.Seat;
            Gap.CheckedSeat=SeatHit.ImpactPoint;
        }
    }
    V HereStanding=Root;
    Gap.RoomHere=Space.Headroom(Root,&HereStanding);
    const double CrawlDepth=Gap.RoomHere?0.:FPassage::CrawlDepth(*this,G,Probe.GetSphereRadius());
    // Compare the load in each lane. A handful of loose goods takes
    // effort to shove aside but leaves a better route than a masonry
    // dead end. Never skip them when testing actual room to stand.
    const double Mass=G.PhysicalMass();
    double Best=-DBL_MAX;
    // The search can squeeze 5% or nudge a loose item. A standing
    // pocket reached that way remains useful if none is clear now.
    // Prefer a pocket the full belly can enter on the next stroke.
    bool ClearStep=false;
    auto Consider=[&](const FPassage& Candidate,double Score,double& Highest,
                      const FCollisionQueryParams* PushLane=nullptr) {
        if(!Candidate.RoomAhead&&(Gap.RoomAhead||Score<=Highest)) return;
        if(ClearStep&&Score<=Highest) return;
        // On a direct level stroke the search has already charged for
        // shoving the loose load. Test the full belly against every other
        // surface. The actual shove and the HUD still see the load.
        const bool Clear=Candidate.RoomAhead&&(&G!=&Player||Candidate.CrawlPoint(*this).IsSet()||
            (PushLane&&!World->SweepTestByChannel(Root,Candidate.Waypoint(),FQuat::Identity,ECC_Visibility,
                FCollisionShape::MakeSphere(FMath::Max(1.,R-.12)),*PushLane)));
        // A bend must actually clear the core to displace a straight
        // pocket. A speculative detour cannot improve that first step.
        const bool AddsTurn=Gap.CrawlTurn.IsZero()&&!Candidate.CrawlTurn.IsZero();
        if(Gap.RoomAhead&&!Clear&&(ClearStep||AddsTurn||Score<=Highest)) return;
        ClearStep=Clear;
        Highest=Score;
        Gap=Candidate;
    };
    struct FTurn {
        V Start,Ray;
        double Distance,Score;
    };
    TArray<FTurn,TInlineAllocator<16>> Turns;
    for(int k=0;k<16;k++) {
        const V Ray=Intended.RotateAngleAxis(22.5*k,Up);
        FCollisionQueryParams Path=Query;
        FHitResult Feel;
        double Load=0.;
        while(World->SweepSingleByChannel(Feel,Root,Root+Ray*Range,FQuat::Identity,ECC_Visibility,Probe,Path)) {
            auto* Obstacle=Feel.GetComponent();
            const auto* Part=Parts.Find(Obstacle);
            if(!Part||!Part->CanNudge(Obstacle,Mass)||Load+Part->ContactMass>Mass*.18) break;
            Load+=Part->ContactMass;
            Path.AddIgnoredComponent(Obstacle);
        }
        double Reach=Feel.bBlockingHit?FMath::Max(0.,double(Feel.Distance)-.09*R):Range;
        // A kerb or a fallen sill can stop a horizontal probe even
        // though the feet already know how to climb it. Check the same
        // tread as Move and sweep the entire core up, then over.
        double Rise=0.;
        if(Reach<1.6*R&&G.UsesPads()&&!G.Curl&&!G.Stun) {
            const double Step=StepRise(G,Ray);
            const V Above=Root+Up*Step;
            if(Step>0.&&!World->SweepTestByChannel(Root,Above,FQuat::Identity,ECC_Visibility,Probe,Query)) {
                FHitResult Top;
                World->SweepSingleByChannel(Top,Above,Above+Ray*Range,FQuat::Identity,ECC_Visibility,Probe,Query);
                const double Clear=Top.bBlockingHit?FMath::Max(0.,double(Top.Distance)-.09*R):Range;
                if(Clear>Reach+Step&&Clear>1.55*R) {
                    Rise=Step;
                    Reach=Clear;
                }
            }
        }
        const V From=Root+Up*Rise;
        const double Advance=Ray|Intended;
        // A sweep stops about one core radius from the next wall.
        // An expanded shoulder is wider and often fails there even
        // when there is a pocket of headroom halfway down the seam.
        double Stand=0.;
        V Walk=V::ZeroVector;
        if(!Gap.RoomHere&&Reach>1.82*R) {
            for(double At=Reach;At>1.82*R;At-=StandSpacing) {
                if(Space.Headroom(From+Ray*At,nullptr,&Walk)) {Stand=At;break;}
            }
        }
        // A broken deck can leave open air beyond the last short step.
        // Price only a supported crawl, at the same spacing used for
        // standing pockets. A full-size stride has its own tread depth.
        auto Lands=[&](double Distance) {
            V Seat=From+Ray*Distance;
            FHitResult Floor;
            return Space.Tread(Seat,CrawlDepth,Floor);
        };
        if(!Gap.RoomHere&&Stand==0.) {
            while(Reach>1.16*R&&!Lands(Reach)) Reach-=StandSpacing;
        }
        double Score=Reach/R*(.67+.33*Advance)+.44*Advance+.31*(Prior|Ray);
        // Keep the first unsupported step in the same lane that passed
        // the standing test. A long ray along the floor can run right
        // underneath the next low beam.
        if(Gap.RoomHere&&Reach>=UprightStep) {
            // StepRise measures the top from Root. A drop to the tread
            // under our feet must not also lower the top of the sill.
            const V StandingAt=Rise>0.?From+Up*(Full-R):HereStanding;
            const V Step=Ray*UprightStep;
            if(Space.ClearStride(StandingAt,Step)) Score+=Range/R+1.;
        }
        Score-=3.7*Load/Mass+.42*Rise/R;
        if(Reach<.53*R&&Feel.bBlockingHit) Score+=.91*(Ray|Feel.ImpactNormal);
        const bool Standing=Stand>0.;
        // An open pocket is preferable to a longer dead end. Continue
        // checking other openings so the chosen turn still favours intent.
        if(!Gap.RoomHere&&!Standing&&Reach>1.16*R) {
            const double Travel=FMath::Min(Reach*.86,3.8*R);
            if(Lands(Travel)) Turns.Add({From+Ray*Travel,Ray,Travel,Score});
        }
        // A long ray back along the tunnel says nothing about an
        // exit. Count the ground lost on that ray until a second leg
        // or a standing pocket actually justifies the retreat. Keep
        // every first leg in Turns so real switchbacks stay available.
        const double ForwardScore=Score+(!Standing&&!Gap.RoomHere?FMath::Min(0.,Advance)*Reach/R:0.);
        auto Candidate=Gap;
        Candidate.Heading=Ray;
        Candidate.Reach=Standing?Stand:Reach;
        Candidate.Elevation=Rise;
        Candidate.RoomAhead=Standing;
        Candidate.StandStep=Walk;
        Consider(Candidate,ForwardScore,Best,Load>0.&&Rise==0.?&Path:nullptr);
    }
    // Standing in a shallow pocket can close off the way forward.
    // Prefer a clear full-size stride whenever one exists.
    if(Gap.RoomHere&&Gap.Reach*(Gap.Heading|Intended)<1.35*Full) {
        for(double Angle:{0.,22.5,-22.5,45.,-45.}) {
            const V Heading=Intended.RotateAngleAxis(Angle,Up);
            if(!NarrowOpening(G,Heading)) continue;
            Gap.Heading=Heading;
            Gap.Reach=2.15*Full;
            Gap.Elevation=0.;
            Gap.Narrow=true;
            break;
        }
    }
    // A 95% probe can see a standing pocket across a blocked slit.
    // Check the bends already found on this pass before settling for it.
    if(ClearStep||Gap.RoomHere) return Gap;
    // At a blind bend the car or fallen wall may force the first step
    // away from daylight. Sweep the entire second leg. Never direct the
    // player through a gap based only on what fits at its far end.
    // Allow room for the shoulders to come past the far side of the beam.
    // In a deep crouch a probe sized to the belly alone ends under its lip.
    const double Beyond=Range+2.*(Full-R);
    const V Goal=Root+Intended*Beyond;
    double BestTurn=-DBL_MAX;
    for(const auto& Turn:Turns) {
        const V Forward=Dir(Goal-Turn.Start);
        for(double Angle:{0.,-45.,45.,-90.,90.}) {
            const V Heading=Forward.RotateAngleAxis(Angle,Up);
            if((Turn.Ray|Heading)<-.62) continue;
            FHitResult Bend;
            World->SweepSingleByChannel(Bend,Turn.Start,Turn.Start+Heading*Beyond,
                FQuat::Identity,ECC_Visibility,Probe,Query);
            const double Clear=Bend.bBlockingHit?double(Bend.Distance)-.11*R:Beyond;
            if(Clear<1.6*R) continue;
            const double Score=Turn.Score+.72*(Clear/R-1.6)+.82*(Heading|Intended);
            if(ClearStep&&Score<=BestTurn) continue;
            double Stand=0.;
            for(double At=Clear;At>1.55*R;At-=R*.78) {
                if(Space.Headroom(Turn.Start+Heading*At)) {Stand=At;break;}
            }
            if(Stand>0.) {
                auto Candidate=Gap;
                Candidate.Heading=Turn.Ray;
                Candidate.Reach=Turn.Distance;
                Candidate.Elevation=Turn.Start.Z-Root.Z;
                Candidate.RoomAhead=true;
                Candidate.StandStep=V::ZeroVector;
                // The first leg ends at the pier. Point around its end,
                // never diagonally through it towards the standing pocket.
                Candidate.CrawlTurn=Heading*FMath::Min(Stand,1.57*R);
                Consider(Candidate,Score,BestTurn);
            } else if(!Gap.RoomAhead&&Score>Best&&((Turn.Start+Heading*Clear-Root)|Intended)>2.*R) {
                Gap.Heading=Turn.Ray;
                Gap.Reach=Turn.Distance;
                Gap.Elevation=Turn.Start.Z-Root.Z;
                Best=Score;
            }
        }
    }
    if(Gap.RoomAhead||G.Squeeze<=0.||Intended.IsNearlyZero()) return Gap;
    // A row of fallen beams may leave an aisle with several bends.
    // Probe connected moves, not just the longest ray in each pocket.
    // Only the first straight run is advertised. Recheck it as the
    // load moves. A route is never permission to move through a body.
    constexpr int Extent=8,Width=Extent*2+1;
    struct FReachable {
        FIntPoint Grid;
        V Where,First;
        double TravelCost,Run,Rank;
        bool Straight;
        V Turn=V::ZeroVector;
        double Elevation=0.;
    };
    bool Seen[Width][Width]={};
    Seen[Extent][Extent]=true;
    TArray<FReachable,TInlineAllocator<96>> Frontier;
    Frontier.Add({FIntPoint::ZeroValue,Root,V::ZeroVector,0.,0.,0.,true});
    const V Right=Up^Intended;
    const double Pitch=1.57*R;
    // A partial sidestep moves the grid with the belly. A full new
    // cell can overshoot the turn and put the next landing in a wall.
    // Recheck the remaining stroke. Only the new search can award
    // standing room along the route beyond that bend.
    const V ToBend=Flat(Passage.Waypoint()-Root);
    const bool FinishBend=&G==&Player&&Passage.RoomAhead&&!Passage.CrawlTurn.IsZero()&&
        (Prior|Passage.Heading)>.99&&(Passage.Intent|Intended)>.99&&Passage.Covers(Root,R)&&
        (ToBend|Passage.Heading)>.05*R&&ToBend.SizeSquared()<FMath::Square(Passage.Reach)&&
        Passage.CrawlPoint(*this).IsSet();
    double Progress=FMath::Max(2.,(Gap.Heading|Intended)*Gap.Reach/R);
    for(int Pass=0;Pass<42&&!Frontier.IsEmpty();Pass++) {
        int Next=0;
        for(int i=1;i<Frontier.Num();i++) if(Frontier[i].Rank>Frontier[Next].Rank) Next=i;
        const FReachable Here=Frontier[Next];
        Frontier.RemoveAtSwap(Next,1,EAllowShrinking::No);
        // Reaching the forward limit under a low beam is no exit.
        // A shorter branch still in the queue can lead to headroom.
        if(Here.Grid.X>=Extent&&ClearStep) break;
        TOptional<FHitResult> GradeSeat;
        constexpr int Moves[8][2]={{1,0},{1,1},{1,-1},{0,1},{0,-1},{-1,1},{-1,-1},{-1,0}};
        for(const auto& Move:Moves) {
            const FIntPoint Grid=Here.Grid+FIntPoint(Move[0],Move[1]);
            if(Grid.X < -3||Grid.X>Extent||FMath::Abs(Grid.Y)>Extent||Seen[Extent+Grid.X][Extent+Grid.Y]) continue;
            V Step=(Intended*Move[0]+Right*Move[1])*Pitch;
            if(!Pass&&FinishBend&&ToBend.SizeSquared()<Step.SizeSquared()&&(Dir(ToBend)|Dir(Step))>.99)
                Step=ToBend;
            const V Heading=Dir(Step);
            V To=Here.Where+Step;
            bool OnTangent=false;
            if(World->SweepTestByChannel(Here.Where,To,FQuat::Identity,ECC_Visibility,Probe,Query)) {
                if(!G.UsesPads()||G.Curl||G.Stun) continue;
                // Use the same test as the actuated step. Sweep the
                // entire belly up to the lip and over the next tread.
                const double Rise=MeasureStep(*this,G,Here.Where,Heading);
                if(Rise>0.) {
                    const V High=Here.Where+Up*Rise;
                    if(World->SweepTestByChannel(Here.Where,High,FQuat::Identity,ECC_Visibility,Probe,Query)) continue;
                    To+=Up*Rise;
                    if(World->SweepTestByChannel(High,To,FQuat::Identity,ECC_Visibility,Probe,Query)) continue;
                } else {
                    // A level sweep enters a rising deck before the shin
                    // reaches a step. Follow the actual tangent only while
                    // both ends bear on that surface and the belly fits.
                    const double Belly=FMath::Max(1.,R-.12);
                    const V Down=Up*(.05*R);
                    if(!GradeSeat.IsSet()) GradeSeat=Trace(Here.Where,Here.Where-Down,Belly,G.Body);
                    const auto& Foot=GradeSeat.GetValue();
                    const V N=Foot.ImpactNormal;
                    if(!Foot.IsValidBlockingHit()||Foot.GetComponent()==Held||N.Z<=.61||(Step|N)>=0.) continue;
                    To-=Up*((Step|N)/N.Z);
                    if(Trace(Here.Where,To,Belly,G.Body).bBlockingHit) continue;
                    const auto End=Trace(To,To-Down,Belly,G.Body);
                    if(!End.IsValidBlockingHit()||End.GetComponent()!=Foot.GetComponent()||
                        End.Item!=Foot.Item||(End.ImpactNormal|N)<.999) continue;
                    OnTangent=true;
                }
            }
            // Reacquire support at each bend. A level test starting on
            // a sill otherwise plans a walk in midair over the next pit.
            FHitResult StepTread;
            if(!Space.Tread(To,1.59*R,StepTread)) continue;
            Seen[Extent+Grid.X][Extent+Grid.Y]=true;
            const V First=Pass?Here.First:Heading;
            const bool Straight=Here.Straight&&(Heading|First)>.99;
            const double Run=Here.Run+(Straight?Step.Size():0.);
            const double TravelCost=Here.TravelCost+(Step.Size()+FMath::Abs(To.Z-Here.Where.Z))/R;
            // Keep clearance from the retreating edge and penalise
            // detours. The previous heading breaks ties in an aisle.
            const double Gain=(To-Root)|Intended;
            const double Rank=Gain/R-.23*TravelCost-.17*FMath::Abs(Grid.Y)+.62*(Prior|First);
            const V Turn=Here.Straight&&!Straight?To-Here.Where:Here.Turn;
            const double Elevation=Straight?To.Z-Root.Z:Here.Elevation;
            Frontier.Add({Grid,To,First,TravelCost,Run,Rank,Straight,Turn,Elevation});
            // A sideways bend can lead to a standing stride even when
            // the longer crawl ranks higher. Only a verified exit can
            // rule out another exit by rank. Keep rear cells as bends.
            if(Gain+UprightStep<-UE_KINDA_SMALL_NUMBER||(ClearStep&&Rank<=Progress)) continue;
            V Walk=V::ZeroVector;
            bool Open=Space.Headroom(To,nullptr,&Walk);
            double Walked=Run,HeightAt=Elevation;
            // A recheck farther up the grade moves the grid with the
            // body. Inspect the swept interval at the same spacing as
            // a direct aisle. Keep the grid nodes themselves unchanged.
            if(!Open&&Straight&&OnTangent) {
                for(double Back=StandSpacing;Back<Step.Size();Back+=StandSpacing) {
                    const V At=FMath::Lerp(To,Here.Where,Back/Step.Size());
                    if(!Space.Headroom(At,nullptr,&Walk)) continue;
                    Walked-=Back;
                    HeightAt=At.Z-Root.Z;
                    Open=true;
                    break;
                }
            }
            if(!Open&&(Gap.RoomAhead||Gain<=2.*R||Rank<=Progress)) continue;
            auto Candidate=Gap;
            Candidate.Heading=First;
            Candidate.Reach=Walked;
            Candidate.Elevation=HeightAt;
            Candidate.RoomAhead=Open;
            Candidate.StandStep=Walk;
            // Only a connected advance that passed the tread and gain
            // checks can offer a bend when there is no standing pocket.
            Candidate.CrawlTurn=Turn;
            Candidate.ThroughCrawl=!Open&&!Turn.IsZero();
            Consider(Candidate,Rank,Progress);
        }
    }
    return Gap;
}

// While the intake is held a pinned creature pushes its soft mantle out
// sideways. The core stays solid. Never expand it into a closed cavity.
FStreet::FRecovery FStreet::SqueezeThrough(FCreature& G,bool Compress,float Dt,V Heading)
{
    const float Full=G.FreeRadius();
    const bool FreeGrowth=!G.Squeeze&&(!Compress||(!G.Trapped&&!NarrowOpening(G,Heading)));
    if(FreeGrowth&&Full<=G.Radius()+.8f) return {Full};
    const bool Pressing=Compress&&!FreeGrowth;
    // Muscle can pass a narrow joist while it has space on either side.
    // Once those folds are trapped too, the volume deficit resists further
    // contraction. Regain the available space using the same clearance
    // and reaction forces as an intentional release.
    const float BackPressure=FMath::SmoothStep(.13,.64,G.LostVolume*Tune.TissuePressure);
    const float Target=Pressing?1.f-.57f*BackPressure:0.f;
    const float Next=FMath::FInterpConstantTo(G.Squeeze,Target,Dt,Target>G.Squeeze?2.36f:1.75f);
    const float Radius=Full*(1.f-.59f*Next);
    const float Rise=Radius-G.Radius();
    if(Rise>0.f&&(FreeGrowth||Next<G.Squeeze)) {
        FCollisionQueryParams Query;
        Query.AddIgnoredComponent(G.Body);
        constexpr float Clearance=.12f;
        const auto Crowded=[&] {
            return World->OverlapBlockingTestByChannel(G.Pos(),FQuat::Identity,ECC_Visibility,
                FCollisionShape::MakeSphere(FMath::Max(1.f,Radius-Clearance)),Query);
        };
        // A bite releases the fold even in flight. If the new sphere
        // fits at its present centre there is no need to stand higher.
        if(FreeGrowth&&!Crowded()) return {Full};
        const V Centre=G.Pos()+Up*Rise;
        const double StepTime=FMath::Max(.001f,Dt);
        const double Rate=FMath::Min(Full*.59*1.75,double(Rise)/StepTime);
        auto TreadDemand=[&] {
            const double Drive=Tune.Gravity+18.*(Rate-G.Body->GetPhysicsLinearVelocity().Z);
            return FMath::Clamp(Drive,.0,3.4*Tune.Gravity);
        };
        // A tread accepted by Move gains at least .61 of the rise in
        // normal clearance. Exclude that tread without losing the whole
        // outward stroke of a small body or a short step.
        constexpr float TreadCosine=.61f;
        const float Inset=FreeGrowth?Clearance:FMath::Min(2.f,Clearance+(1.f-TreadCosine)*Rise);
        TArray<FOverlapResult> Blocking;
        if(World->OverlapMultiByChannel(Blocking,Centre,FQuat::Identity,ECC_Visibility,
            FCollisionShape::MakeSphere(FMath::Max(1.f,Radius-Inset)),Query)) {
            // Recover volume by pressing against a finite load. A dropped
            // brick can roll away, but a heavy roof can still hold us down.
            const double Force=G.PhysicalMass()*5110./FMath::Max(1,Blocking.Num());
            int Bearing=Blocking.Num();
            V Reaction=V::ZeroVector;
            for(const auto& Hit:Blocking) {
                auto* M=Hit.GetComponent();
                if(!M||!Hit.bBlockingHit) continue;
                auto* Rigid=M->GetBodyInstance(NAME_None,true,Hit.GetItemIndex());
                V At;
                if(!Rigid||Rigid->GetDistanceToBody(G.Pos(),At)<=0.) continue;
                const V Out=(At-G.Pos()).GetSafeNormal();
                const bool Loose=M->IsSimulatingPhysics();
                // The tread has yet to lift the centre. Both a fixed
                // roof and a loose stone take only the radial stroke
                // left after closing the gap to the current body.
                const double Gap=FMath::Max(0.,V::Dist(G.Pos(),At)-G.Radius());
                const double Reach=Rate-Gap/StepTime;
                const V Surface=Loose?M->GetPhysicsLinearVelocityAtPoint(At):M->GetComponentVelocity();
                const double Leaving=(Surface-G.Body->GetPhysicsLinearVelocity())|Out;
                if(Reach<=0.||Leaving>=Reach) {
                    // A meal can demand more space than the muscle
                    // reaches in one tick. Leave the obstacle unloaded.
                    // If the growing body already needs that headroom,
                    // standing higher would only wedge it more tightly.
                    const bool LowCeiling=FreeGrowth&&Out.Z*Rise>Clearance&&Gap+Leaving*StepTime<Rise-Clearance;
                    if(!LowCeiling) --Bearing;
                    continue;
                }
                double Reduced=G.PhysicalMass();
                if(Loose) {
                    const double Kg=PointMass(*Rigid,At,Out);
                    Reduced=Kg*G.PhysicalMass()/(Kg+G.PhysicalMass());
                }
                const double Limit=Loose?FMath::Min(Force,M->GetMass()*7160.):Force;
                const double Lift=FMath::Min(Limit,Reduced*(Reach-Leaving)/StepTime);
                if(Loose) M->AddForceAtLocation(Out*Lift,At);
                // Pressing a shoulder into a heavy face must shift the
                // body toward the empty side, even when the face is fixed.
                Reaction-=Out*Lift;
            }
            if(Bearing) {
                G.Body->AddForce(Reaction);
                return {G.Radius()};
            }
            // A receding load is still inside the standing envelope.
            // Keep the fold until it clears. A loaded tread may advance
            // the core, but the shoulder cannot push across the gap.
            if(!FreeGrowth) return {G.Radius(),TreadDemand()};
        }
        // The standing position has headroom, but the soles must
        // actually move the core there. Grow only into space already
        // available around the centre of mass. The step solver below
        // the hips applies the demand to the loaded feet and belly.
        if(FreeGrowth||Crowded()) {
            // A single planted paw sometimes lifts only a fraction of
            // the requested rise. Keep that clearance as the next part
            // of the step. Never move the centre or grow through the
            // tread to make the stroke come out to an entire frame.
            float Clear=G.Radius(),BlockedRadius=Radius;
            while(BlockedRadius-Clear>.125f) {
                const float Probe=(BlockedRadius+Clear)*.5f;
                if(World->OverlapBlockingTestByChannel(G.Pos(),FQuat::Identity,ECC_Visibility,
                    FCollisionShape::MakeSphere(Probe),Query)) BlockedRadius=Probe;
                else Clear=Probe;
            }
            if(!FreeGrowth&&Clear>G.Radius()) {
                const double Delta=Clear-G.Radius();
                G.Squeeze=FMath::Max(Next,(1.f-Clear/Full)/.59f);
                if(Review&&Demolition&& &G==&Player)
                    UE_LOG(LogTemp,Display,TEXT("Sole recovery %.3f gained %.2f of %.2f cm"),
                        Time,Delta,Rise);
            }
            return {Clear,TreadDemand()};
        }
    }
    if(!G.Squeeze&&Next>0.f) UE_LOG(LogTemp,Display,TEXT("%s squeezing under debris at %.2f s"),&G==&Player?TEXT("Player"):TEXT("Opponent"),Time);
    if((G.Squeeze>0)!=(Next>0)) {
        G.Body->SetPhysMaterialOverride(Next>0?Mucus:FleshContact);
        if(Next<=0) UE_LOG(LogTemp,Display,TEXT("%s mantle recovered full radius at %.2f s %s"),&G==&Player?TEXT("Player"):TEXT("Opponent"),Time,*G.Pos().ToCompactString());
    }
    G.Squeeze=Next;
    return {Radius};
}

// Return from the wide collapse shot to the creature, even if a roof is
// still overhead. A near clipping plane cuts through the foreground of
// the pile. The stones around the creature remain visible and solid.
// Do not pull the section plane back into a slab just because the
// creature has been knocked into the air. Let the cut approach the
// surface below, keeping a margin when the feet are bearing weight.
double FStreet::BurialFloor() const
{
    const V At=Player.Pos();
    const double R=Player.Radius(),Sole=At.Z-R;
    const auto Land=Trace(At,At-Up*(R+2.*Player.FreeRadius()),.19*R,Player.Body,Held);
    if(!Land.bBlockingHit||Land.bStartPenetrating||Land.ImpactNormal.Z<.5) return Sole;
    const double Gap=FMath::Max(0.,Sole-Land.ImpactPoint.Z);
    return Sole-Gap*FMath::SmoothStep(18.,44.,Gap);
}

void FStreet::LeaveBurial()
{
    BuriedUntil=-100.;
    if(BurialClip<=0.) return;
    BurialClip=0.;
    BurialArm=V::ZeroVector;
    BurialRate=V::ZeroVector;
    BurialRise=0.;
    LiftFraming=0.;
    Emerged=Time;
    CoreLight->SetVisibility(false);
    if(auto* PC=World->GetFirstPlayerController();PC&&PC->PlayerCameraManager)
        PC->PlayerCameraManager->SetGameCameraCutThisFrame();
    UE_LOG(LogTemp,Display,TEXT("Clear of overhead rubble at %.2f s %s"),Time,*Player.Pos().ToCompactString());
}

bool FStreet::BurialView(float Dt)
{
    // Keep the last clear sight line through debris until rematch.
    // A swallowed core has neither a free radius nor a target to orbit.
    if(Defeat) return BurialClip>0.;
    const V P=Player.Pos();
    const double R=Player.FreeRadius();
    // A pin can lift for one simulation step. Leave this view only when
    // both the mantle and a chase arm have enough space again.
    auto Obstructed=[&](V End,V Offset=V::ZeroVector,double Radius=19.) {
        const auto Top=Trace(P+Offset,End+Offset,Radius,Player.Body,Held);
        const auto* Slab=Parts.Find(Top.GetComponent());
        return Slab&&(Slab->Kind==FPart::Loose||Slab->Kind==FPart::FallingSpan);
    };
    bool Under=Player.Trapped||Obstructed(P+Up*(R+172.));
    if(Under&&BurialClip<=0.) {
        // A post can pin one shoulder without burying the camera.
        // Leave the orbit in the player's hands when most of the
        // space over the body and a path behind it are still clear.
        int Blocked=0;
        for(int i=0;i<8;i++) {
            const V Offset=V(FMath::Cos(i*PI*.25),FMath::Sin(i*PI*.25),0.)*(.76*R);
            if(Obstructed(P+Up*(R+172.),Offset,FMath::Min(.08*R,9.))) ++Blocked;
        }
        const V LookBack=Dir(View.Vector());
        const V Back=P-LookBack*R*2.7+Up*R*1.72;
        const V Side=(Up^LookBack)*R*1.42;
        // A narrow bar tangent to the ring can intersect three
        // neighbouring sweeps. Require cover over half the ring
        // or a blocked retreat before cutting inside it.
        Under=Blocked>=4||(Obstructed(Back+Side)&&Obstructed(Back-Side));
        if(ControlRun) UE_LOG(LogTemp,Display,TEXT("Overhead %d rays %d burial %d"),Frame-48,Blocked,int(Under));
    }
    if(!Under&&BurialClip>0.) {
        const V Behind=P-Player.Facing*R*2.7+Up*R*1.72;
        const V Side=(Up^Player.Facing)*R*1.42;
        Under=Player.Squeeze>.22f||(Obstructed(Behind+Side)&&Obstructed(Behind-Side));
    }
    if(Under) BuriedUntil=Time+.81f;
    // A recovered mantle with a clear overhead path and chase arm
    // can return to the street sooner. Keep the longer hold in a seam.
    if(!Under&&BurialClip>0.&&Player.Squeeze==0&&Time<BuriedUntil&&Time>=BuriedUntil-.55f) {
        const V Behind=P-Dir(View.Vector())*R*3.4+Up*R*2.7;
        if(!Trace(P,Behind,47.,Player.Body,Held).bBlockingHit) BuriedUntil=Time;
    }
    if(Time>=BuriedUntil) {
        const bool Rise=BurialClip>0.&&Orbit()&&!Targeting();
        LeaveBurial();
        if(Rise) {
            // Recover only the automatic oblique view. Movement and
            // any new mouse input keep their requested direction.
            ExitPan={FMath::FindDeltaAngleDegrees(View.Yaw,Lens.Yaw),
                FMath::FindDeltaAngleDegrees(View.Pitch,Lens.Pitch)};
        }
        return false;
    }
    if(!CoreLight) {
        CoreLight=Component<UPointLightComponent>();
        CoreLight->SetIntensityUnits(ELightUnits::Lumens);
        CoreLight->SetLightColor(FLinearColor(1.f,.71f,.54f));
        CoreLight->SetAttenuationRadius(611.f);
        CoreLight->SetCastShadows(true);
    }
    // The eye can rise several body radii during the descent. Remove
    // last frame's screen-space adjustment before testing the orbit,
    // just as we do when rebuilding the eye from Target + BurialArm.
    const V OrbitEye=Camera-Lens.RotateVector(Up)*BurialRise;
    const double Range=V::Dist(P,OrbitEye);
    // The final orbit length already has a descending section. Keep
    // dollying from its actual position even if the aftershocks stopped
    // before it reached normal range. Preserve cuts from remote views.
    const double Handoff=StreetLens::BurialRange(R);
    const bool Incoming=(OutsideFall&&!Orbit())||
        (BurialClip>0.&&V::DistSquared(P,OrbitEye-BurialArm)<R*R);
    const bool Wide=Range<.37*R||Range>(Incoming?2.*Handoff:Handoff);
    if(BurialClip<=0.) {
        CoreLight->SetVisibility(true);
        if(Wide) if(auto* PC=World->GetFirstPlayerController();PC&&PC->PlayerCameraManager)
            PC->PlayerCameraManager->SetGameCameraCutThisFrame();
        UE_LOG(LogTemp,Display,TEXT("Inside the rubble at %.2f s %s"),Time,*P.ToCompactString());
    }
    // Stay on the viewer's side of the action. A hit can spin the
    // creature through a half turn in one physics step.
    const V PriorArm=BurialClip>0.?BurialArm:Camera-P;
    // The mouse still controls travel when the mantle is pinned. Keep
    // an oblique view down that route instead of circling a spinning hip.
    const V Look=Dir(View.Vector());
    // When the forelegs take the weight, look across the shoulders.
    // From directly behind, the back covers the whole working hand.
    const double Pinch=FMath::SmoothStep(.0,.85,double(Player.Squeeze));
    // Look past the nearer hip along the route, with the working
    // elbow in profile. Keep the current flank when both sides give
    // the same view. A changing route must not orbit the player.
    const V AcrossRoute=Up^Look;
    const double Flank=(PriorArm|AcrossRoute)<0.?-1.:1.;
    const V Preferred=Dir(Look*(.59*Pinch-1.)+AcrossRoute*(.46+.54*Pinch)*Flank);
    const V PreviousHeading=Flat(PriorArm).GetSafeNormal(1.e-6,Preferred);
    const double Bearing=FMath::FixedTurn(PreviousHeading.Rotation().Yaw,Preferred.Rotation().Yaw,33.);
    const V Out=Wide?PreviousHeading:Rot(0.,Bearing,0.).Vector();
    // A close bumper can occupy the entire near plane as we pass a
    // parked car. Lift the sight line progressively over its actual hull.
    double Lift=0.;
    for(auto* Vehicle:Vehicles) {
        if(Vehicle->Bounds.GetBox().ComputeSquaredDistanceToPoint(P)>FMath::Square(4.2*R)) continue;
        V Nearest;
        const double Gap=ClosestBearing(Vehicle,Coachwork.Find(Vehicle),P,Nearest);
        if(Gap<=0.) continue;
        Lift=FMath::Max(Lift,(1.-FMath::SmoothStep(.67,3.8,Gap/R))*FMath::Max(0.,Dir(Nearest-P)|Out));
    }
    // Centre the cut on the live core, not the top of a free-standing
    // body. Both the lens and its section plane track the contraction.
    const double Core=Player.Radius();
    // Frame the blow being wound up against the ceiling. At full reach
    // both the braced feet and the loaded tip must fit the vertical FOV.
    // Aim the clearance probes through the animal rather than the slab.
    const double Overhead=FMath::SmoothStep(.38,.93,Player.Strike.Z);
    const double Blow=Player.Swing>0?1.:FMath::Max(Player.Returning(),FMath::SmoothStep(.015,.39,double(Player.Charge)));
    LiftFraming=FMath::FInterpConstantTo(LiftFraming,float(Overhead*Blow),Dt,Blow>LiftFraming?5.8f:2.4f);
    const double Raise=LiftFraming*Core/R;
    // During a lift the real upward stroke can be hidden behind the
    // bearing long before release. Give the hand and the receiving
    // face the same search as a level punch while storing the stroke.
    // After release the shove follows the load that took the impulse.
    const bool ChargingLift=Player.Trapped&&Player.Charge>0.f&&Player.Strike.Z>.8;
    const double Punch=FMath::Max(Blow,FMath::SmoothStep(.012,.19,double(Player.Charge)))*
        (ChargingLift?1.:1.-Overhead);
    // Anticipate a rival entering the passage. A tight crop on the
    // mantle can put the oncoming shoulders behind the section plane.
    // Keep the loaded foot near centre and make room along the attack.
    const bool Duel=Rival.Body&&Rival.Mass>0.;
    const V ToRival=Duel?Rival.Pos()-P:V::ZeroVector;
    const double OtherRadius=Duel?Rival.FreeRadius():0.;
    const double Threat=Duel?1.-FMath::SmoothStep(2.58,4.87,ToRival.Size()/(R+OtherRadius)):0.;
    const V Target=P+Up*Core*.11+ToRival.GetClampedToMaxSize(1.94*R)*(.37*Threat);
    // Close in as the body narrows. A street-length arm pushes
    // the bottom ray through the road and leaves the actual obstruction
    // between the corrected cut and the animal.
    const double Dip=FMath::Clamp((-View.Pitch-8.)/35.,-.42,.76);
    // As the shoulders spread out and the core approaches the road,
    // a low boom runs out of clearance for the bottom of the frame.
    // Gain that clearance vertically before reaching past the shoulder.
    // Standing under an overhang still needs a sight line over the
    // nearer shoulder. Let an extended stroke return to a lower angle.
    const double Overhang=(Player.Trapped?.84:.37)*(1.-Pinch)*(1.-LiftFraming);
    // From directly above a flattened mantle its visible outline can
    // cover every loaded foot. Start the search at a three-quarter view.
    const double BraceView=Pinch*(1.-LiftFraming);
    // The lower edge of the frame needs more clearance while
    // crossing a shelf at speed. Rise before the shelf reaches the
    // shoulder, then settle back to hand level as the body stops.
    const double Passing=BraceView*FMath::SmoothStep(112.,337.,Player.Body->GetPhysicsLinearVelocity().Size2D());
    const V Base=Out*(3.04-1.62*Pinch-.47*Lift+4.41*Raise+1.04*BraceView-.84*Passing)+
        Up*(1.23+Overhang+(1.33+Dip)*Pinch+1.31*Lift+2.28*Raise-1.54*BraceView+.97*Passing);
    const V Previous=BurialClip>0.?BurialArm:Camera-Target;
    const Rot Facing=Base.Rotation();
    // Prefer a gap with free space over both flanks. A single central
    // sight ray can miss a girder that occludes half the animal.
    FCollisionQueryParams Query;
    Query.AddIgnoredComponent(Player.Body);
    if(Held) Query.AddIgnoredComponent(Held);
    // Reserve room below the eye for the bottom edge of the frame.
    // The compressed animal gets a shorter orbit at shallow pitch so a
    // foreground cut can reach its outline without crossing the street.
    const V PitchAxis=Base.GetSafeNormal();
    const double HalfY=StreetLens::HalfHeight();
    const double Drop=HalfY*PitchAxis.Size2D();
    const double FloorClearance=Target.Z-BurialFloor()-6.;
    const double Gate=(FloorClearance+Core*(PitchAxis.Z+Drop))/FMath::Max(.08,Drop);
    // A low belly spreads past the core. Reserve room for the elbows
    // and their footing even when the collision sphere is very small.
    const double MinSight=FMath::Max(3.86*Core,2.29*R);
    const double StanceRange=FMath::Lerp(Base.Size()*R,
        FMath::Clamp(Gate,MinSight,FMath::Max(MinSight,Base.Size()*R)),Pinch*(1.-LiftFraming));
    // Reserve the vertical space for the striking foot and the far
    // shoulder while the player is still storing the stroke. A check
    // against a loose stone can release that space in a single frame.
    const double Spare=FMath::Max(0.,2.55*R-Core*2.);
    const double Room=FMath::Min(7.43*R,OtherRadius*4.04+ToRival.Size()*.41);
    const double Sight=FMath::Lerp(StanceRange,FMath::Max(Room,StanceRange),Threat)+Spare*Pinch*Blow;
    // Test the same part of the view that will remain after the
    // foreground cut. A ray aimed at the core can hit a wall behind
    // the shoulder, or miss a stone in front of an outstretched foot.
    const FTransform& FrameOf=Player.Hide->GetComponentTransform();
    TArray<V,TInlineAllocator<512>> Outline;
    const int StrideCount=FMath::Max(1,FMath::DivideAndRoundUp(Player.Pose.Num(),432));
    for(int i=0;i<Player.Pose.Num();i+=StrideCount)
        Outline.Add(FrameOf.TransformPosition(Player.Pose[i])-Target);
    struct FContactView {
        V Ankle;
        bool Front;
        // Shoulder to wrist, in order down this same loaded leg.
        TArray<V,TInlineAllocator<24>> Section[4];
        TArray<V,TInlineAllocator<48>> Palm;
    };
    TArray<FContactView,TInlineAllocator<6>> Footing;
    // A lifting arm still needs a supporting paw. The wide framing
    // for the tip can be at full extension while the elbow bears down.
    FHitResult Resisting;
    const double Pushing=Punch>.01?0.:ShoulderContact.Follow(Time,P,R,Resisting);
    const double Jack=ChargingLift?Punch:(ShoulderContact.LiftStartZ.IsSet()?Pushing:0.);
    const double BearingView=FMath::Max(BraceView,Jack);
    int Forelegs=0;
    double LowestBearing=DBL_MAX;
    const V SpeedNow=Player.Body->GetPhysicsLinearVelocity();
    for(const auto& Leg:Player.Plants) {
        Outline.Add(Leg.Point-Target);
        if(BearingView>.0&&Player.Support(Leg,SpeedNow)>0.) {
            LowestBearing=FMath::Min(LowestBearing,Leg.Point.Z);
            const V Ankle=Leg.Point+Leg.Normal*(R*.092);
            const bool Leading=Leg.Index==6||Leg.Index==7;
            auto& Limb=Footing.AddDefaulted_GetRef();
            Limb.Ankle=Ankle;
            Limb.Front=Leading;
            Forelegs+=Leading;
            if(Leading&&Player.UsesPads()) {
                const auto& Bind=LoadScan(Player.Anatomy)[0];
                // Use the surface in the current pose. A compressed
                // shoulder may lie well below its original joint.
                const int Bone=(Leg.Index-5)*3;
                for(int i=0;i<Player.Pose.Num();i+=FMath::Max(1,StrideCount/4)) {
                    if(Bind.Bones[i].R!=Bone||Bind.Weights[i].A>177) continue;
                    const double Z=Bind.P[i].Z;
                    if(Z<.18) Limb.Palm.Add(FrameOf.TransformPosition(Player.Pose[i]));
                    const int Joint=FMath::RoundToInt((.93-Z)/.21);
                    if(Joint>=0&&Joint<4&&FMath::Abs(Z-(.93-.21*Joint))<.098)
                        Limb.Section[Joint].Add(FrameOf.TransformPosition(Player.Pose[i]));
                }
            }
        }
    }
    // Seeing the back is insufficient when a joist hides the next
    // foothold. Probe the centre and flanks of the tested opening, at
    // shoulder height and just above the floor. Stay inside the actual
    // clear lane so a wall beyond the gap does not steer the camera.
    TArray<V,TInlineAllocator<8>> Path;
    // Once there is a measured crawl, use its fixed endpoint. The
    // body can have moved since the route search, especially on slopes.
    const auto Opening=Player.Squeeze>.05f?StreetLens::CrawlPoint(*this):TOptional<V>();
    if(Passage.Reach>.55*Core&&!Passage.Heading.IsNearlyZero()) {
        const double Advance=FMath::Min(Passage.Reach*.82,Core*2.7);
        const V Forward=Passage.Heading;
        const V Ahead=Opening.Get(P+Forward*Advance);
        if(Opening.IsSet()) Path.Add(Ahead);
        for(double Span:{-.39,.39}) {
            const V Lane=Ahead+(Up^Forward)*(Core*Span);
            Path.Add(Lane-Up*(Core*.61));
            Path.Add(Lane+Up*(Core*.68));
        }
    }
    for(double Span:{-.44,.44}) Path.Add(P+Up*(Core*.74)+(Up^Look)*(Core*Span));
    // A clear view of the back can still hide a horizontal strike
    // completely. Look for an angle that separates the contacted face
    // from the nearer silhouette, even as the arm winds up.
    // The wrist can reach beyond the hull of the torso, especially
    // when the forelegs are carrying it under a low opening. Include
    // the real arm in the gate and keep the near plane ahead of it.
    TArray<V,TInlineAllocator<128>> ArmOutline;
    TArray<V,TInlineAllocator<4>> WorkingArm;
    const auto* ArmSkin=Player.Tendon&&Player.Tendon->IsVisible()?Player.Tendon->GetProcMeshSection(0):nullptr;
    if(ArmSkin&&!ArmSkin->ProcVertexBuffer.IsEmpty()) {
        const auto& Fingers=ArmSkin->ProcVertexBuffer;
        const auto& Transform=Player.Tendon->GetComponentTransform();
        const int Pitch=LoadScan(Player.Anatomy)[0].Rims[0].Num();
        for(int i=1;i<FSkinStrip::ArmRows;i+=4) {
            V Middle=V::ZeroVector;
            for(int j=0;j<8;j++) {
                const int Index=i*Pitch+j*Pitch/8;
                const V At=Transform.TransformPosition(Fingers[Index].Position);
                ArmOutline.Add(At-Target);
                Middle+=At;
            }
            if(i==13||i==25||i==37||i==45) WorkingArm.Add(Middle/8.);
        }
    }
    // The leg is still attached by fascia. Include the two rims in
    // the same camera fit as a striking arm. Once separated it travels
    // as loose meat without dragging the camera after it.
    auto* TornLeg=Player.CutCenter!=INDEX_NONE?Cast<Skin>(Player.Torn.Get()):nullptr;
    const auto* TornSurface=TornLeg?TornLeg->GetProcMeshSection(0):nullptr;
    V CutAxis=V::ZeroVector;
    if(TornSurface) {
        const FTransform& LooseFrame=TornLeg->GetComponentTransform();
        for(const auto& Tie:Player.TearLinks) {
            const V End=LooseFrame.TransformPosition(TornSurface->ProcVertexBuffer[Tie.Limb].Position);
            const V Start=FrameOf.TransformPosition(Player.Pose[Tie.Mantle]);
            ArmOutline.Add(End-Target);
            ArmOutline.Add(Start-Target);
            CutAxis+=End-Start;
        }
        CutAxis.Normalize();
    }
    if(Punch>.01) {
        // Use the stroke that would actually be released at this
        // charge. After contact a loose receiver can move with the pad.
        const double Effort=Player.Charge>0.?Player.Charge:Player.Power;
        const double Extension=Player.Swing>.16f&&!Player.Connected?Player.ExtensionAt(Player.Swing):0.;
        Resisting=Trace(Player.StrokePoint(Effort,Extension),Player.StrokePoint(Effort,1.),
            Core*Player.StrikePad(Effort),Player.Body);
        if(ChargingLift&&Resisting.bStartPenetrating) {
            // A broadening pad can already rest against its bearing.
            // Only use a real entry on that same surface.
            const auto Face=Trace(P,Player.StrokePoint(Effort,1.),0.,Player.Body,Held);
            if(Face.IsValidBlockingHit()&&Face.GetComponent()==Resisting.GetComponent()&&
                Face.Item==Resisting.Item) Resisting=Face;
        }
        if(Player.Connected&&Player.DrivingStroke()&&Player.Receiver.IsValid()) {
            V Surface;
            if(Player.Receiver->GetClosestPointOnCollision(Player.ContactPoint,Surface)>0.) {
                Resisting.bBlockingHit=true;
                Resisting.bStartPenetrating=false;
                Resisting.ImpactPoint=Surface;
                Resisting.ImpactNormal=(Player.ContactPoint-Surface).GetSafeNormal();
            }
        }
    }
    // At full reach the ordinary low boom can still be above a
    // level slab. Search at body height while this underside is live.
    // A close ceiling can hide both the cue and the first impulse.
    // While resting against it, let the same orbit see the underside.
    // Leave the travel view alone once a crawl or a threat takes over.
    double RoofWeight=0.;
    if(Player.Trapped&&Pinch>0.&&Punch==0.&&Pushing==0.&&Threat==0.&&!Wide&&Passing==0.) {
        FHitResult Roof;
        if(OverburdenAt(Player,P,Core,&Roof)) {
            const V Delta=Roof.ImpactPoint-P;
            const auto Face=Trace(P,Roof.ImpactPoint+Delta.GetSafeNormal()*2.,0.,Player.Body,Held);
            if(Face.IsValidBlockingHit()&&Face.GetComponent()==Roof.GetComponent()&&Face.ImpactNormal.Z<0.) {
                RoofWeight=Pinch*(1.-FMath::SmoothStep(Core,R,Delta.Size()));
                if(RoofWeight>0.) Resisting=Face;
            }
        }
    }
    const double BearingLoad=FMath::Max(Pushing,RoofWeight);
    const double Reaction=FMath::Max(Punch,BearingLoad);
    const bool UnderLoad=Reaction>0.&&Resisting.IsValidBlockingHit()&&
        Resisting.ImpactPoint.Z>P.Z&&Resisting.ImpactNormal.Z<0.;
    double LowOrbit=UnderLoad?0.:13.;
    // Limit changes in projected size, independent of the animal's
    // scale. A fold can leave the frame faster than a comfortable dolly
    // can follow. Reserve the outside of the frame for that excursion.
    auto TrackDistance=[&](double Wanted,double Guard) {
        if(Wide) return Wanted;
        return StreetLens::TrackDistance(Previous.Size(),Wanted,Guard,Dt);
    };
    // Reserve part of the gate for shake and moving limbs. The orbit
    // can use the remaining lower margin to look over a foreground beam.
    const double LowerGate=.86*HalfY;
    const double RiseLimit=StreetLens::RiseBudget(R,BraceView,Threat,Previous.Size(),MinSight);
    // The centre sweep can see the road through a gap while both feet
    // are already on a higher ledge. Ease the eye toward that tread as
    // we cross. Only the real floor below the core limits the cut.
    double RiseClearance=FloorClearance;
    if(!Wide&&!UnderLoad&&BraceView>0.&&!Footing.IsEmpty()) {
        const double OnTread=Target.Z-FMath::Min(LowestBearing,P.Z-Core)-6.;
        const double Crossing=FMath::SmoothStep(0.,Core,SpeedNow.Size2D()*Tune.OrbitRamp);
        RiseClearance=FMath::Lerp(FloorClearance,FMath::Min(FloorClearance,OnTread),Crossing);
    }
    int ViewWidth=0,ViewHeight=0;
    const bool LooseFlank=Pinch>0.&&Player.Severed&&Threat==0.;
    const bool KeepWalls=Orbit()&&!Wide&&Pinch==0.&&Threat==0.&&!Held&&!UnderLoad&&
        !Player.DrivingStroke()&&Player.Charge<=0.f;
    if(Threat>0.||LooseFlank||KeepWalls) if(auto* PC=World->GetFirstPlayerController()) PC->GetViewportSize(ViewWidth,ViewHeight);
    const double ViewRatio=ViewWidth>0&&ViewHeight>0?double(ViewWidth)/ViewHeight:16./9.;
    // Under load the kick is vertical in the image. Include every eye
    // position up to the permitted rise before deciding what can show.
    const double Kick=FMath::Abs(Shake*31.*.23*Tune.CameraShake);
    auto Pedestal=[&](V Axis,V Eye,V ScreenUp,double Cut,double Spare) {
        const double Limit=FMath::Max(0.,FMath::Min(Spare,RiseLimit));
        double Headroom=Limit;
        if(UnderLoad) {
            // Screen up can carry a level boom through the underside.
            // Ease toward the last rise that keeps the contact sample
            // on the open side. The floor still limits the actual cut.
            const V Normal=Resisting.ImpactNormal;
            const double Into=-(ScreenUp|Normal),Gap=(Eye-Resisting.ImpactPoint)|Normal;
            // A descending boom may still be above a rotating beam.
            // Clearance is then zero. Let the previous rise ease out
            // instead of requesting the full upward travel again.
            if(Into>0.)
                Headroom=FMath::Lerp(Limit,FMath::Clamp((Gap-.09*Core)/Into,0.,Limit),Reaction);
        }
        return StreetLens::Pedestal(Eye.Z-Target.Z+RiseClearance,Cut,Axis.Z,Axis.Size2D(),
            Limit,BurialRise,Dt,Headroom);
    };
    struct FSightLine {
        double Coverage=1.,FloorPitch=0.,Contact=0.,Torso=0.;
        int Palms=0;
        bool FrontFacing=false,SeatVisible=false;
        bool SeesOpening=false;
    };
    auto Clearance=[&](V Axis,double* FaceView=nullptr,int* SeenFeet=nullptr,int* SeenFront=nullptr,FSightLine* Measure=nullptr) {
        const V Side=Dir(Up^Axis);
        const V High=Axis^Side;
        double Distance=Sight,Front=Core,Guard=Core;
        double Bottom=DBL_MAX;
        for(V At:Outline) {
            const double Height=At|Axis;
            Bottom=FMath::Min(Bottom,(At|High)-LowerGate*Height);
            Front=FMath::Max(Front,Height+3.);
            const double Span=FMath::Max(FMath::Abs(At|High)/.379,FMath::Abs(At|Side)/.683);
            Distance=FMath::Max(Distance,Height+Span);
            Guard=FMath::Max(Guard,Height+.745*Span);
        }
        for(V At:ArmOutline) {
            const double Height=At|Axis;
            Bottom=FMath::Min(Bottom,(At|High)-LowerGate*Height);
            Front=FMath::Max(Front,Height+3.);
            const double Span=FMath::Max(FMath::Abs(At|High)/.379,FMath::Abs(At|Side)/.683);
            Distance=FMath::Max(Distance,Height+Span);
            Guard=FMath::Max(Guard,Height+.745*Span);
        }
        // Judge the view from the position the camera can actually
        // reach this step. The folded shoulder can change depth faster
        // than the boom retracts after a lift.
        const double Desired=Distance;
        Distance=TrackDistance(Desired,Guard);
        const double SpareHeight=Bottom+LowerGate*Distance;
        // Keep the opponent's leading surface on the visible side of
        // the debris cut. Approximate the silhouette while scoring,
        // then use the exact skin and striking pad on the chosen view.
        if(Threat>0.) {
            auto Project=[&](V At) {
                const V D=At-Target;
                return V(Distance-(D|Axis),D|Side,D|High);
            };
            auto Include=[&](const FBox& Bounds) {
                const double NearDepth=StreetLens::FirstDepth(Bounds,ViewRatio,RiseLimit,Kick);
                if(NearDepth<Distance-Front) Front=Distance-NearDepth;
            };
            const V Centre=Project(Rival.Pos());
            const V ShellSize(1.21*OtherRadius);
            Include(FBox(Centre-ShellSize,Centre+ShellSize));
            if(Rival.Flexor.Active&&Rival.Tendon&&Rival.Tendon->IsVisible()) {
                FBox ReachBox(ForceInit);
                for(const V& Joint:Rival.Flexor.P) ReachBox+=Project(Joint);
                Include(ReachBox.ExpandBy(.37*OtherRadius));
            }
        }
        const double Rise=Pedestal(Axis,Target+Axis*Distance,High,Distance-Front,SpareHeight);
        // Cover the projected gate. Prefer skin facing this lens near
        // the centre of each cell. An outlying knuckle beside a beam
        // must not stand in for all the trunk hidden behind the beam.
        constexpr int Width=7,Middle=Width/2;
        struct FProbeCell { V Point; double Depth=-DBL_MAX; };
        FProbeCell SitesInView[Width*Width];
        for(V At:Outline) {
            const double Height=At|Axis;
            const double Perspective=Middle/(FMath::Max(1.,Distance-Height)*.404);
            const double U=(At|Side)*Perspective,Vt=((At|High)-Rise)*Perspective;
            const int X=FMath::RoundToInt(U),Y=FMath::RoundToInt(Vt);
            if(FMath::Abs(X)>Middle||FMath::Abs(Y)>Middle) continue;
            FProbeCell& Sample=SitesInView[X+Middle+Width*(Y+Middle)];
            const double Centre=FMath::Square(X-U)+FMath::Square(Y-Vt);
            const double Rank=Height-Centre*R*.85;
            if(Rank>Sample.Depth) Sample={At,Rank};
        }
        const V OffsetEye=Axis*Distance+High*Rise;
        const V Eye=Target+OffsetEye;
        const double Floor=(OffsetEye.Z+FloorClearance)/FMath::Max(.08,Axis.Z+HalfY*Axis.Size2D());
        const double Cut=FMath::Max(2.,FMath::Min(Distance-Front,Floor));
        double Clear=0.,Total=0.,Heart=0.,Shown=0.;
        const V ToCore=P-Eye;
        uint32 Rows[Width]{},Columns[Width]{};
        for(int i=0;i<Width*Width;i++) {
            const auto& Sample=SitesInView[i];
            if(Sample.Depth==-DBL_MAX) continue;
            const V Ray=Sample.Point-OffsetEye;
            const V Start=Eye+Ray*(Cut/FMath::Max(1.,Distance-(Sample.Point|Axis)));
            const V End=Target+Sample.Point;
            const int X=i%Width-Middle,Y=i/Width-Middle;
            const double Weight=1./(1.+.087*(X*X+Y*Y));
            Total+=Weight;
            // A long limb can occupy more cells than the folded torso.
            // Weight rays through the physical core independently of
            // silhouette area, even when the working hand shifts the aim.
            const V Miss=ToCore-Ray*((Ray|ToCore)/FMath::Max(1.,Ray.SizeSquared()));
            const double CentreWeight=1.-FMath::SmoothStep(.25,1.56,Miss.SizeSquared()/(Core*Core));
            Heart+=CentreWeight;
            if(!World->LineTraceTestByChannel(Start,End,ECC_Visibility,Query)) {
                Clear+=Weight;
                Shown+=CentreWeight;
                Rows[i/Width]|=1u<<(i%Width);
                Columns[i%Width]|=1u<<(i/Width);
            }
        }
        // A narrow girder across the spine may leave most of the skin
        // visible in two disconnected halves. A stone over just the far
        // edge should cost less. Only count actual obscured skin, never
        // empty space between a raised hand and the chest.
        auto Straddles=[](uint32 Line,int k) {
            return (Line&((1u<<k)-1))!=0&&(Line>>(k+1))!=0;
        };
        double Split=0.;
        for(int y=0;y<Width;y++) for(int x=0;x<Width;x++) {
            if(SitesInView[y*Width+x].Depth==-DBL_MAX||(Rows[y]&(1u<<x))) continue;
            if(Straddles(Rows[y],x)||Straddles(Columns[x],y)) {
                const int U=x-Middle,W=y-Middle;
                Split+=1./(1.+.087*(U*U+W*W));
            }
        }
        // A broad slab crossing the upper frame can obscure all of
        // the escape route while barely touching the projected hide.
        auto BehindSkin=[&](V Ray,double RayDepth) {
            const double Scale=Middle/(RayDepth*.404);
            const int X=FMath::RoundToInt((Ray|Side)*Scale),Y=FMath::RoundToInt((Ray|High)*Scale);
            if(FMath::Abs(X)>Middle||FMath::Abs(Y)>Middle) return false;
            const auto& Near=SitesInView[X+Middle+Width*(Y+Middle)];
            return Near.Depth>-DBL_MAX&&Distance-(Near.Point|Axis)<RayDepth-.09*Core;
        };
        double Open=0.;
        bool SeesOpening=false;
        const auto Probe=FCollisionShape::MakeSphere(FMath::Max(1.5,.041*Core));
        for(int i=0;i<Path.Num();++i) {
            const V At=Path[i];
            const V Ray=At-Eye;
            const double Depth=-(Ray|Axis);
            if(Depth<Cut||FMath::Abs(Ray|Side)>.72*Depth||FMath::Abs(Ray|High)>.414*Depth) continue;
            const V Start=Eye+Ray*(Cut/Depth);
            // The final pair belongs to the shoulders. The opening
            // ahead can be hidden behind either shoulder or the back.
            if(Opening.IsSet()&&i+2<Path.Num()&&BehindSkin(Ray,Depth)) continue;
            if(!World->SweepTestByChannel(Start,At,FQuat::Identity,ECC_Visibility,Probe,Query)) {
                if(i==0&&Opening.IsSet()) SeesOpening=true;
                Open++;
            }
        }
        const double Exposure=1.-(Heart-Shown)/FMath::Max(1.,Heart);
        const double Body=Total>0.?Clear/(Total+1.6*Split)*FMath::Lerp(1.,Exposure,.63*Pinch):1.;
        if(Measure) {
            Measure->Torso=Measure->Coverage=Total>0.?Clear/Total:1.;
            // As the fist comes forward the eye retreats. At a low
            // angle the street will stop the cut before it reaches the
            // concrete. Start looking over that concrete during wind-up.
            const double Ahead=StreetLens::TrackDistance(Distance,Desired,Guard,Tune.OrbitRamp);
            const double ClearanceZ=FloorClearance+Rise*Axis.Size2D();
            Measure->FloorPitch=StreetLens::FloorPitch(ClearanceZ,Front,FMath::Max(Distance,Ahead));
        }
        if(Measure) Measure->SeesOpening=SeesOpening;
        // The centre of a supported step is the actual destination.
        // When the player is not exchanging blows, give seeing it the
        // same weight as the shoulders and all four lane margins together.
        const double Steering=Opening.IsSet()?1.-FMath::Clamp(FMath::Max3(Punch,Pushing,Threat),0.,1.):0.;
        const double FrameShare=.34*Steering*double(SeesOpening);
        double Visibility=Body*(.66+.34*Open/Path.Num()+FrameShare);
        // A low street can leave an entire detached leg in the foreground
        // beside an otherwise clear shoulder. Only price a broad span of
        // the same piece between the actual cut and the nearest skin.
        if(LooseFlank&&Cut<Distance-Front&&Body>0.) for(double Sign:{-1.,1.}) {
            auto AtFlank=[&](double Across) {
                const V Ray=-Axis+HalfY*(Side*(Sign*ViewRatio*Across)-High/3.);
                FHitResult Hit;
                World->LineTraceSingleByChannel(Hit,Eye+Ray*Cut,Eye+Ray*(Distance-Front),ECC_Visibility,Query);
                return Hit.GetComponent();
            };
            auto* Leg=AtFlank(.5);
            if(!Leg||Leg==Player.Torn.Get()||Leg==Player.Grip.Get()) continue;
            const auto* Piece=Parts.Find(Leg);
            if(!Piece||!Piece->DetachedLeg()||AtFlank(.75)!=Leg) continue;
            const double Gap=1.-.25*Pinch;
            if(Measure) Measure->Coverage=FMath::Min(Measure->Coverage,Gap);
            Visibility*=Gap;
            break;
        }
        if(TornSurface) {
            // Keep the near and far wound edges apart in projection.
            const double Together=FMath::Square(CutAxis|Axis);
            Visibility*=1.-.39*Together;
        }
        if(Threat>0.) {
            // A side view separates the attacker from the pinned
            // shoulder. Check the actual projected space, including
            // the part hidden behind the near plane.
            const V RivalRay=Rival.Pos()-Eye;
            const double Far=-(RivalRay|Axis);
            const double WidthLeft=Far*.75-FMath::Abs(RivalRay|Side);
            const double Headroom=Far*.414-FMath::Abs(RivalRay|High);
            const double Border=FMath::Min3(WidthLeft,Headroom,Far-Cut);
            const double Framed=FMath::SmoothStep(-.16,1.08,Border/OtherRadius);
            const double Across=FMath::Abs(ToRival|Side);
            const double Separation=FMath::SmoothStep(.16,.88,Across/FMath::Max(1.,ToRival.Size2D()));
            // Even before both subjects fit, lead the orbit towards
            // the open flank instead of waiting for the wrist to land.
            const double Readable=.44*Separation+Framed*(.21+.35*Separation);
            if(FaceView) UE_LOG(LogTemp,Display,TEXT("Rival framing %.2f weight %.2f in frame %.2f separation %.2f margin %.1f"),
                Time,Threat,Framed,Separation,Border);
            Visibility*=1.-.49*Threat*(1.-Readable);
        }
        double Stance=1.,SupportView=0.;
        if(!Footing.IsEmpty()) {
            int Seen=0,Leading=0,Complete=0;
            double Purchase=0.;
            auto ClearJoint=[&](V At,bool Sole) {
                const V Ray=At-Eye;
                const double Depth=-(Ray|Axis);
                if(Depth<Cut||FMath::Abs(Ray|Side)>(Sole?.711:.704)*Depth||
                   FMath::Abs(Ray|High)>(Sole?.409:.405)*Depth) return false;
                const V ToEye=-Ray.GetSafeNormal();
                if(Outline.ContainsByPredicate([&](const V& Point) {
                    const V Offset=Point+(Target-At);
                    const double Ahead=Offset|ToEye;
                    return Ahead>(Sole?.224:.17)*R&&Offset.SizeSquared()-Ahead*Ahead<FMath::Square((Sole?.144:.117)*R);
                })) return false;
                return !World->LineTraceTestByChannel(Eye+Ray*(Cut/Depth),At,ECC_Visibility,Query);
            };
            // A compressed palm can roll around the planted point. Use
            // the exposed side of its skin just as for the wrist above it.
            auto NearSide=[&](const auto& Ring) {
                V Surface=Ring[0];
                for(V At:Ring) if(((At-Surface)|Axis)>0.) Surface=At;
                return Surface;
            };
            for(const auto& Limb:Footing) {
                const bool PlantVisible=ClearJoint(Limb.Palm.IsEmpty()?Limb.Ankle:NearSide(Limb.Palm),true);
                Seen+=PlantVisible;
                if(!Limb.Front) continue;
                Leading+=PlantVisible;
                // A slab can hide the pad from every angle. Follow
                // the exposed skin out from the torso so we can still
                // see the elbow take weight. Stop at the first beam.
                int Links=0;
                for(const auto& Ring:Limb.Section) {
                    if(Ring.IsEmpty()||!ClearJoint(NearSide(Ring),false)) break;
                    ++Links;
                }
                const bool Whole=Links==4&&PlantVisible;
                Complete+=Whole;
                Purchase=FMath::Max(Purchase,(Links+int(Whole))/5.);
            }
            if(SeenFeet) *SeenFeet=Seen;
            const double Readable=Seen?(.76+.24*Seen/Footing.Num()):0.;
            if(SeenFront) *SeenFront=Leading;
            if(Measure) Measure->Palms=Leading;
            if(SeenFront&&Forelegs) UE_LOG(LogTemp,Display,TEXT("Brace sight %.2f bearing %d palms %d entire %d"),
                Time,Forelegs,Leading,Complete);
            const double Working=Forelegs==0?Readable:Readable*(Leading==0?.33:.61+.39*Purchase);
            // Keep the entire linked leg in frame if one is bearing
            // weight. An overhead view of the broad back can otherwise
            // outrank every view through the gap under a joist.
            const double Across=FMath::Abs(Axis|AcrossRoute);
            const double Angle=FMath::SmoothStep(.25,.78,Across)*
                (1.-.86*FMath::SmoothStep(.42,.91,Axis.Z));
            SupportView=BearingView*FMath::Sqrt(Body)*(.18+.82*Angle)*
                (.17*Readable+.27*Working+.56*Purchase);
            Stance=1.-BearingView*(1.-Working);
            Visibility*=1.-.47*(1.-Stance);
        }
        // A ray to the struck face can be clear while the loaded
        // elbow is behind the torso or the wrist is below the gate.
        // Look along the moving chain and reward seeing both joints.
        double Chain=1.;
        if(Punch>.01&&!WorkingArm.IsEmpty()) {
            int Seen=0;
            for(V At:WorkingArm) {
                const V Ray=At-Eye;
                const double Depth=-(Ray|Axis);
                if(Depth<Cut||FMath::Abs(Ray|Side)>.68*Depth||FMath::Abs(Ray|High)>.39*Depth) continue;
                const V ToEye=-Ray.GetSafeNormal();
                if(Outline.ContainsByPredicate([&](V Point) {
                    const V Offset=Point+(Target-At);
                    const double Ahead=Offset|ToEye;
                    return Ahead>.25*Core&&Offset.SizeSquared()-Ahead*Ahead<FMath::Square(.23*Core);
                })) continue;
                const V Start=Eye+Ray*(Cut/Depth);
                if(!World->LineTraceTestByChannel(Start,At,ECC_Visibility,Query)) Seen++;
            }
            Chain=double(Seen)/WorkingArm.Num();
            if(FaceView) UE_LOG(LogTemp,Display,TEXT("Arm visibility %.2f load %.2f samples %d visible %d"),
                Time,Punch,WorkingArm.Num(),Seen);
            Visibility*=1.-.24*Punch*(1.-Chain);
        }
        // A clear shot down the arm foreshortens every joint into
        // the shoulder. Allow the orbit to lead a loading strike even
        // when there is no exposed patch of the wall to aim at yet.
        if(Punch>.01) {
            const V Reach=Resisting.bBlockingHit&&!Resisting.bStartPenetrating?
                Resisting.ImpactPoint-P:Player.Strike*Core;
            const double Spread=V::VectorPlaneProject(Reach.GetSafeNormal(),Axis).Size();
            const double Oblique=FMath::SmoothStep(.39,.91,Spread)*(1.-.6*FMath::SmoothStep(.69,.94,Axis.Z));
            Visibility+=.37*Punch*Oblique*Body*(.34+.66*Chain)*Stance;
        }
        Visibility+=SupportView*(.79+.41*Punch*Chain);
        // Keep a foot in view when possible, but the body carrying
        // it must also be visible through the opening.
        Visibility*=FMath::Lerp(.36,1.,FMath::SmoothStep(.25,.79,Body));
        if(!Resisting.bBlockingHit||Resisting.bStartPenetrating) return Visibility;
        const V Normal=Resisting.ImpactNormal;
        const V Touch=Resisting.ImpactPoint+Normal*(Core*.09);
        // Even a level punch can catch the lip of a slab. The air
        // in front of the pad can be visible from behind that face.
        const double Incidence=(Eye-Resisting.ImpactPoint).GetSafeNormal()|Normal;
        if(Measure) Measure->Coverage=FMath::Min(Measure->Coverage,
            1.-Reaction*(1.-FMath::SmoothStep(0.,.09/.43,Incidence)));
        if(((Eye-Touch)|Normal)<=0.) {
            if(FaceView) *FaceView=0.;
            return Visibility;
        }
        if(Measure) Measure->FrontFacing=true;
        const V Tangent=(Up^Normal).GetSafeNormal(1.e-6,Side);
        const V Vertical=Normal^Tangent;
        // A loose rim can turn away while all four rays to the air
        // ahead of it remain clear. During recoil follow the finite
        // face that took the load. A winding strike still aims in air.
        const V SeatCentre=BearingLoad>0.?V(Resisting.ImpactPoint):Touch;
        double Exposed=0.;
        for(V At:{SeatCentre,SeatCentre+Tangent*(Core*.38),SeatCentre-Tangent*(Core*.38),SeatCentre+Vertical*(Core*.43)}) {
            const V Ray=At-Eye;
            const double Depth=-(Ray|Axis);
            if(Depth<Cut||FMath::Abs(Ray|Side)>.69*Depth||FMath::Abs(Ray|High)>.395*Depth) continue;
            const V Start=Eye+Ray*(Cut/Depth);
            if(BearingLoad>0.) {
                FHitResult Lip;
                if(!World->LineTraceSingleByChannel(Lip,Start,At+Ray.GetSafeNormal(),ECC_Visibility,Query)||
                    !Lip.IsValidBlockingHit()||Lip.GetComponent()!=Resisting.GetComponent()||
                    V::DistSquared(Lip.ImpactPoint,At)>1.||(Lip.ImpactNormal|Normal)<=0.) continue;
            } else if(World->LineTraceTestByChannel(Start,At,ECC_Visibility,Query)) continue;
            // Hide has no physics body. Reuse its projected depth to
            // reject an unobstructed ray which passes through the back.
            if(BehindSkin(Ray,Depth)) continue;
            if(Measure&&At==SeatCentre) Measure->SeatVisible=true;
            Exposed+=.25;
        }
        // A visible torso alone gives no purchase on a shove. A
        // slab between the eye and the working surface can hide it
        // even at normal incidence. Recover until half the patch shows.
        if(Measure) {
            Measure->Contact=Exposed;
            Measure->Coverage=FMath::Min(Measure->Coverage,
                1.-Reaction*(1.-FMath::Min(1.,2.*Exposed)));
        }
        if(FaceView) *FaceView=Exposed;
        // A pocket can hide the actual contact from every direction.
        // Keep a useful view of the body and its support even there.
        // Give clear views of the reaction a bonus which is strongest
        // when they also retain the wrist, a planted limb and the torso.
        const double ContactView=Punch*(.12+.42*Chain+.19*Stance)+BearingLoad*(.29+.32*Stance);
        return Visibility+ContactView*FMath::Sqrt(Exposed*Body);
    };
    // Steering starts at the current eye. A clear view of the hand
    // can lie between two samples of the preferred orbit. Keep that
    // view in the search as the creature turns beneath the camera.
    const Rot OldAngle=Previous.Rotation();
    FSightLine Current;
    const double PriorScore=Clearance(Previous.GetSafeNormal(),nullptr,nullptr,nullptr,&Current);
    const double Visible=FMath::Min(PriorScore,Current.Coverage);
    Rot Choice=Facing;
    double Best=Clearance(Facing.Vector());
    double Rank=Best;
    if(!Wide) {
        const Rot Slip=(Facing-OldAngle).GetNormalized();
        const double Preference=.00169*FMath::Abs(Slip.Yaw)+.0037*FMath::Abs(Slip.Pitch);
        const double Keep=PriorScore-Preference*(1.-.78*BraceView)+.072*BraceView*FMath::SmoothStep(.32,.68,Visible);
        if(Keep>Rank) {Rank=Keep;Best=PriorScore;Choice=OldAngle;}
    }
    if(Best<.975||Visible<.79||Punch>.01||Pushing>.01||Threat>.01||(Opening.IsSet()&&!Current.SeesOpening)) {
        const double Blocked=1.-FMath::SmoothStep(.36,.86,Wide?Best:Visible);
        auto Consider=[&](Rot Angle,double Yaw,double Pitch) {
            const double Visibility=Clearance(Angle.Vector());
            const double Pan=FMath::Abs(FMath::FindDeltaAngleDegrees(Previous.Rotation().Yaw,Angle.Yaw));
            // Once a block hides the shoulders, a clear rear-quarter
            // view beats the nominal orbit. Still turn through the
            // intervening angles at the ordinary camera speed limit.
            const double Grade=Visibility-(Wide?.16:1.-.74*Blocked)*(1.-.55*Threat)*
                (.048+.00169*FMath::Abs(Yaw)+.0037*FMath::Abs(Pitch)+.0014*Pan);
            if(Grade>Rank) {Rank=Grade;Best=Visibility;Choice=Angle;}
        };
        for(double Yaw:{0.,-23.,23.,-52.,52.,-82.,82.,-122.,122.,180.}) {
            if(FMath::Abs(Yaw)>90.&&Blocked<.32&&!Wide&&Punch<.33) continue;
            if(UnderLoad) Consider(Rot(0.,Facing.Yaw+Yaw,0.),Yaw,-Facing.Pitch);
            for(double Pitch:{0.,-15.,14.,31.,52.}) {
                if((!Yaw&&!Pitch)||(Pitch>31.&&Facing.Pitch+31.>=72.)) continue;
                Consider(Rot(FMath::Clamp(Facing.Pitch+Pitch,14.+2.*BraceView,72.),Facing.Yaw+Yaw,0.),Yaw,Pitch);
            }
        }
    }
    if(!Wide&&Current.FloorPitch>OldAngle.Pitch) {
        // A distant strike angle can score well while every view on
        // the way there is blind. Prefer a reachable, clear view above
        // the same shoulder when the bottom of the gate is obstructed.
        FSightLine Raised;
        const Rot Over(Current.FloorPitch,OldAngle.Yaw,0.);
        const double Score=Clearance(Over.Vector(),nullptr,nullptr,nullptr,&Raised);
        const double Grade=Score-.0014*(Over.Pitch-OldAngle.Pitch);
        const double Gain=FMath::Max(0.,Raised.Coverage-Current.Coverage);
        const double SavedTurn=FMath::Abs(FMath::FindDeltaAngleDegrees(OldAngle.Yaw,Choice.Yaw));
        const double Lead=FMath::Min(1.,SavedTurn/(Tune.OrbitSpeed*Tune.OrbitRamp));
        if(Grade+Gain*Lead>Rank) {Best=Score;Choice=Over;}
    }
    // The bearing can leave before the eye turns to a distant opening.
    // If dropping on this flank already shows the underside and the
    // body, reserve the available turn for that shorter descent.
    bool Descending=false;
    // At a side bearing the low gap may sit between the normal
    // orbit and the floor. Try the same flank halfway down.
    const double LowGap=UnderLoad?0.:7.+BraceView;
    // A ray to the edge of a slab can miss the beam that hides
    // the actual shoulder contact. Judge a side shove at its centre.
    // Keep checking the low lane until the shove ends. Returning to
    // the normal pitch as soon as the centre appears can hide it again.
    const bool SeekSeat=UnderLoad?Current.Contact==0.:!Current.SeatVisible||OldAngle.Pitch<LowOrbit;
    if(!Wide&&BearingLoad>0.&&SeekSeat&&OldAngle.Pitch>LowGap) {
        const Rot Below(LowGap,OldAngle.Yaw,0.);
        FSightLine Lane;
        const double Score=Clearance(Below.Vector(),nullptr,nullptr,nullptr,&Lane);
        // A grazing ray reduces coverage even when all of the
        // working surface is exposed. Check the torso separately.
        const bool Opens=UnderLoad?
            Lane.Contact>=.5&&Lane.Torso>=.79&&Lane.Coverage>=Current.Coverage:
            Lane.FrontFacing&&Lane.Torso>=Current.Torso&&Lane.Palms>=Current.Palms&&
            Lane.Contact>=Current.Contact&&(Lane.SeatVisible||Lane.Palms>Current.Palms);
        if(Opens&&Score>=PriorScore) {
            LowOrbit=LowGap;
            Descending=true;
            Choice=Below;
            Best=Score;
        }
    }
    // When the loaded shoulder moves under a slab, track the nearest
    // open edge as it passes instead of waiting for it to clear the lens.
    const double Urgency=Descending?1.:1.-FMath::SmoothStep(.44,.9,Visible);
    Rot Approach=FMath::RInterpTo(OldAngle,Choice,Dt,3.8+Urgency*6.);
    const double Speed=Tune.OrbitSpeed*(.53+.47*Urgency);
    const double RateChange=Tune.OrbitSpeed*Dt/Tune.OrbitRamp;
    if(Descending&&UnderLoad&&Dt>.0001f) {
        // The underside is already open on this flank. Use the fastest
        // pitch step that can brake to level. N decreasing steps with
        // decrement B cover N*step - B*N*(N-1)/2 degrees.
        const double BrakeStep=RateChange*Dt,BrakeGap=OldAngle.Pitch-Choice.Pitch;
        const double BrakeFrames=FMath::Max(1.,FMath::CeilToDouble(FMath::Sqrt(.25+2.*BrakeGap/BrakeStep)-.5));
        const double PitchStep=BrakeGap/BrakeFrames+.5*(BrakeFrames-1.)*BrakeStep;
        // A residual yaw shares the acceleration budget. Only take this
        // step if we can shed that yaw and enter the braking arc now.
        if(V::Dist(BurialRate,V(0.,-PitchStep/Dt,0.))<=RateChange)
            Approach.Pitch=OldAngle.Pitch-PitchStep;
    }
    // Evaluate the angle we can reach with the current turning rate.
    // Pitch and yaw draw on one angular budget. A change of shoulder
    // must first brake the old turn before accelerating the other way.
    auto TurnGoal=[&](Rot Wanted) {
        const Rot Gap=(Wanted-OldAngle).GetNormalized();
        return V(Gap.Yaw,Gap.Pitch,0.).GetClampedToMaxSize(Speed*Dt)/FMath::Max(.0001,double(Dt));
    };
    auto NextAngle=[&](Rot From,V PriorRate,V Goal) {
        const V Rate=PriorRate+(Goal-PriorRate).GetClampedToMaxSize(RateChange);
        Rot Reachable=From+Rot(Rate.Y*Dt,Rate.X*Dt,0.);
        Reachable.Pitch=FMath::Clamp(Reachable.Pitch,FMath::Min(From.Pitch,LowOrbit),FMath::Max(From.Pitch,75.));
        return Reachable;
    };
    const V TurnRate=TurnGoal(Approach);
    Rot DirectionToEye=Wide?Choice:NextAngle(OldAngle,BurialRate,TurnRate);
    if(!Wide) {
        // Two clear views can have a beam between them. Test the actual
        // next position of the moving eye. Take the clearer edge of the
        // beam within the same angular speed limit.
        const double Direct=Clearance(DirectionToEye.Vector());
        if(Direct<.79||Direct+.12<Visible) {
            const double Step=Speed*Dt;
            if(Step>.001) {
                const Rot IntendedStep=(FMath::RInterpConstantTo(OldAngle,Approach,Dt,Speed)-OldAngle).GetNormalized();
                // An intervening shelf may cover both the present view
                // and the next step. A purely local search then parks
                // the eye behind it. Look through the turn far enough
                // to find the side that actually opens out.
                const double Blind=FMath::SmoothStep(.11,.49,Best-Visible)*
                    (1.-FMath::SmoothStep(.41,.72,Visible));
                const double Drift=FMath::Clamp((Visible-.26)*.18,.025,.11)+.16*Blind;
                auto Route=[&](Rot Near,V Goal,double Score) {
                    if(Blind<=.01) return Score;
                    // The first step toward a gap can still be braking
                    // away from it. Carry the turn through the same ramp.
                    const double Steps=FMath::Min(4.,.19/FMath::Max(.001,double(Dt)));
                    Rot Peek=OldAngle;
                    for(int i=0;i<Steps;++i) {
                        const Rot Arc=(Near-Peek).GetNormalized();
                        Peek+=Arc*FMath::Min(1.,Steps-i);
                        if(i+1<Steps) Near=NextAngle(Peek,V(Arc.Yaw,Arc.Pitch,0.)/Dt,Goal);
                    }
                    return FMath::Lerp(Score,Clearance(Peek.Vector()),Blind*.54);
                };
                double LocalBest=Route(DirectionToEye,TurnRate,Direct);
                for(auto Delta:{FVector2D(0.,0.),FVector2D(1.,0.),FVector2D(-1.,0.),
                    FVector2D(0.,1.),FVector2D(0.,-1.),FVector2D(.707,.707),FVector2D(-.707,.707),
                    FVector2D(.707,-.707),FVector2D(-.707,-.707)}) {
                    const V CandidateRate=TurnGoal(OldAngle+Rot(Delta.Y*Step,Delta.X*Step,0.));
                    const Rot Candidate=NextAngle(OldAngle,BurialRate,CandidateRate);
                    const double Miss=FVector2D(Delta.X-IntendedStep.Yaw/Step,Delta.Y-IntendedStep.Pitch/Step).Size();
                    const double Grade=Route(Candidate,CandidateRate,Clearance(Candidate.Vector()))-Drift*Miss-.033;
                    if(Grade>LocalBest) {LocalBest=Grade;DirectionToEye=Candidate;}
                }
            }
        }
    }
    const Rot Turned=(DirectionToEye-OldAngle).GetNormalized();
    BurialRate=Wide||Dt<.0001f?V::ZeroVector:V(Turned.Yaw,Turned.Pitch,0.)/Dt;
    const V Boom=DirectionToEye.Vector();
    // The compressed sphere bounds only the core. Frame the actual
    // mantle, including the near shoulder as it bulges around a beam.
    // These slopes leave headroom within the camera's 77 degree gate.
    const V Side=Dir(Up^Boom);
    const V Vertical=Boom^Side;
    const V LocalAim=FrameOf.InverseTransformPosition(Target);
    auto LocalAxis=[&](V Axis){return FrameOf.InverseTransformVectorNoScale(Axis)*FrameOf.GetScale3D();};
    const V Depth=LocalAxis(Boom),Across=LocalAxis(Side),High=LocalAxis(Vertical);
    double FrameDistance=Sight,FrameGuard=Core;
    for(const V& Vertex:Player.Pose) {
        const V Ray=Vertex-LocalAim;
        const double Fit=FMath::Max(FMath::Abs(Ray|High)/.379,FMath::Abs(Ray|Across)/.683);
        FrameDistance=FMath::Max(FrameDistance,(Ray|Depth)+Fit);
        FrameGuard=FMath::Max(FrameGuard,(Ray|Depth)+.745*Fit);
    }
    for(V At:ArmOutline) {
        const double Fit=FMath::Max(FMath::Abs(At|Vertical)/.379,FMath::Abs(At|Side)/.683);
        FrameDistance=FMath::Max(FrameDistance,(At|Boom)+Fit);
        FrameGuard=FMath::Max(FrameGuard,(At|Boom)+.745*Fit);
    }
    const double Reach=TrackDistance(FrameDistance,FrameGuard);
    if(Review&&FrameGuard>Reach+.01)
        UE_LOG(LogTemp,Display,TEXT("Framing reserve %.3f previous %.1f desired %.1f margin %.1f reached %.1f blow %.2f pinch %.2f"),
            Time,Previous.Size(),FrameDistance,FrameGuard,Reach,Blow,Pinch);
    if(Review&&Frame%4==0) {
        double FaceView=-1.;
        int VisibleFeet=0;
        int VisibleForelegs=0;
        const double CurrentView=Clearance(Boom,&FaceView,&VisibleFeet,&VisibleForelegs);
        if(BearingView>.5) UE_LOG(LogTemp,Display,TEXT("Loaded palms %.2f visible %d bearing %d"),
            Time,VisibleForelegs,Forelegs);
        if(BearingView>.5) UE_LOG(LogTemp,Display,TEXT("Loaded feet %.2f visible %d bearing %d"),
            Time,VisibleFeet,Footing.Num());
        UE_LOG(LogTemp,Display,TEXT("Sight %.2f actual %.3f best %.3f yaw %.1f pitch %.1f pan %.1f range %.1f"),
            Time,CurrentView,Best,DirectionToEye.Yaw,DirectionToEye.Pitch,
            FMath::Abs(FMath::FindDeltaAngleDegrees(OldAngle.Yaw,DirectionToEye.Yaw)),Reach);
        if(FaceView>=0.&&Pushing>0.) { UE_LOG(LogTemp,Display,TEXT("Shove visibility %.2f load %.2f face %.2f"),
            Time,Pushing,FaceView); }
        else if(FaceView>=0.&&RoofWeight==0.) UE_LOG(LogTemp,Display,TEXT("Strike visibility %.2f load %.2f face %.2f"),
            Time,Punch,FaceView);
    }
    BurialArm=Boom*Reach;
    Camera=Target+BurialArm;
    Rot Aim=(Target-Camera).Rotation();
    if(LiftFraming>0) {
        const double Foot=(P-Up*Core-Camera).Rotation().Pitch;
        const double Tip=(P+Up*(5.05*Core)-Camera).Rotation().Pitch;
        Aim.Pitch=FMath::Lerp(Aim.Pitch,(Foot+Tip)*.5,double(LiftFraming));
    }
    Lens=Wide?Aim:FMath::RInterpConstantTo(Lens,Aim,Dt,213.);
    const auto Obstacle=Trace(Target,Camera,Core*.18,Player.Body,Held);
    const double Shell=Core*1.03;
    double Space=Obstacle.bBlockingHit?FMath::Clamp(double(Obstacle.Distance)-2.,Core*.94,Shell):Shell;
    // The section plane can pass through debris but must clear the
    // deformed body. Project the live pose onto the camera axis.
    const V Towards=-Lens.Vector();
    const V ScreenUp=Lens.RotateVector(Up);
    const V LowerEdge=ScreenUp-Towards*LowerGate;
    double Margin=DBL_MAX;
    auto Bound=[&](const FTransform& Basis,const auto& Vertices,auto Position) {
        const V Direction=Basis.InverseTransformVectorNoScale(Towards)*Basis.GetScale3D();
        const V Low=Basis.InverseTransformVectorNoScale(LowerEdge)*Basis.GetScale3D();
        double Front=-DBL_MAX,Bottom=DBL_MAX;
        for(const auto& Vertex:Vertices) {
            const V& Point=Position(Vertex);
            Front=FMath::Max(Front,Point|Direction);
            Bottom=FMath::Min(Bottom,Point|Low);
        }
        Margin=FMath::Min(Margin,Bottom+((Basis.GetLocation()-Camera)|LowerEdge));
        return Front+((Basis.GetLocation()-Target)|Towards);
    };
    auto Posed=[](const V& Point)->const V& {return Point;};
    auto Printed=[](const FProcMeshVertex& Vertex)->const V& {return Vertex.Position;};
    Space=FMath::Max(Space,Bound(FrameOf,Player.Pose,Posed)+2.);
    if(ArmSkin) Space=FMath::Max(Space,Bound(Player.Tendon->GetComponentTransform(),ArmSkin->ProcVertexBuffer,Printed)+2.);
    if(TornSurface) Space=FMath::Max(Space,Bound(TornLeg->GetComponentTransform(),TornSurface->ProcVertexBuffer,Printed)+2.);
    if(Threat>0.&&Rival.Hide) {
        const V ScreenRight=Lens.RotateVector(V::RightVector);
        auto RivalBound=[&](const FTransform& Basis,const auto& Vertices,auto Position) {
            FBox Bounds(ForceInit);
            for(const auto& Vertex:Vertices) {
                const V Ray=Basis.TransformPosition(Position(Vertex))-Camera;
                Bounds+=V(-(Ray|Towards),Ray|ScreenRight,Ray|ScreenUp);
            }
            const double NearDepth=StreetLens::FirstDepth(Bounds,ViewRatio,RiseLimit,Kick);
            if(NearDepth==DBL_MAX) return -DBL_MAX;
            Margin=FMath::Min(Margin,Bounds.Min.Z+FMath::Max(2.,NearDepth)*LowerGate);
            return ((Camera-Target)|Towards)-NearDepth;
        };
        double Front=FMath::Max(0.,RivalBound(Rival.Hide->GetComponentTransform(),Rival.Pose,Posed));
        if(Rival.Tendon&&Rival.Tendon->IsVisible())
            if(const auto* SkinMesh=Rival.Tendon->GetProcMeshSection(0))
                Front=FMath::Max(Front,RivalBound(Rival.Tendon->GetComponentTransform(),SkinMesh->ProcVertexBuffer,Printed));
        if(Review&&Front>Space) UE_LOG(LogTemp,Display,TEXT("Rival in front of cut %.3f by %.2f cm eye clearance %.2f"),
            Time,Front-Space,((Camera-Target)|Towards)-Front);
        Space=FMath::Max(Space,Front+2.);
    }
    BurialClip=FMath::Max(2.,((Camera-Target)|Towards)-Space);
    BurialRise=Pedestal(Towards,Camera,ScreenUp,BurialClip,Margin);
    Camera+=ScreenUp*BurialRise;
    // A roof over a standing player can start the section with a clear
    // chase arm. Keep a fixed wall at the edge of that open view.
    if(KeepWalls) {
        const V GateSide=Lens.RotateVector(V::RightVector)*(HalfY*ViewRatio);
        const double GateDrop=Towards.Z+HalfY*FMath::Abs(ScreenUp.Z)+FMath::Abs(GateSide.Z);
        const double GateDepth=FMath::Min(double(BurialClip),
            (Camera.Z-Target.Z+FloorClearance+Kick)/FMath::Max(.001,GateDrop));
        double WallClip=GateDepth;
        if(GateDepth>2.) for(double Sign:{-1.,1.}) {
            const V Edge=Camera+(GateSide*Sign-Towards)*GateDepth;
            auto Rim=Trace(Camera,Edge,0.,Player.Body,Held);
            const auto* SideWall=Parts.Find(Rim.GetComponent());
            // The first hit can be the floor the eye is already cutting
            // through. Look past it once for the wall. The core tests
            // below still include the floor and every moving load.
            if(SideWall&&SideWall->Kind==FPart::Floor) {
                Rim=Trace(Camera,Edge,0.,Player.Body,Rim.GetComponent());
                SideWall=Parts.Find(Rim.GetComponent());
            }
            if(Rim.IsValidBlockingHit()&&SideWall&&SideWall->Kind==FPart::Wall)
                WallClip=FMath::Min(WallClip,FMath::Max(2.,Rim.Time*GateDepth-2.));
        }
        // Test only the slice restored by the nearer plane. A slab on
        // the far side of both planes does not need a deeper section.
        if(WallClip<GateDepth) {
            for(V Offset:{V::ZeroVector,V(0.,.43,0.),V(0.,-.43,0.),Up*.43,-Up*.43}) {
                const V ToPoint=P+Lens.RotateVector(Offset)*Core-Camera;
                const V PerDepth=ToPoint/FMath::Max(1.,-(ToPoint|Towards));
                const V OldStart=Camera+PerDepth*GateDepth;
                const auto Restored=Trace(Camera+PerDepth*WallClip,OldStart,0.,Player.Body,Held);
                if(!Restored.bBlockingHit) continue;
                const auto PriorHit=Trace(OldStart,Camera+ToPoint,0.,Player.Body,Held);
                if(!PriorHit.bBlockingHit||PriorHit.GetComponent()!=Restored.GetComponent()||PriorHit.Item!=Restored.Item) {
                    WallClip=GateDepth;
                    break;
                }
            }
            if(WallClip<GateDepth) BurialClip=WallClip;
        }
    }
    if(Review&&Demolition) UE_LOG(LogTemp,Display,TEXT("Buried rise %.2f actual %.2f margin %.2f"),Time,BurialRise,Margin);
    // Place the warm bounce on the open side of the nearest stone.
    const double FillGap=Obstacle.bBlockingHit?Obstacle.Distance:Core*1.84;
    CoreLight->SetWorldLocation(Target+Boom*FMath::Clamp(FillGap-.07*Core,.77*Core,1.84*Core));
    CoreLight->SetSourceRadius(Core*.72);
    // Keep the fill broader than the shoulder. The daylight already
    // present in an open doorway must not burn out the tissue on a pin.
    const double Shade=1.-FMath::SmoothStep(.44,.94,Best);
    CoreLight->SetIntensity((.51+Shade*2.7+Player.Charge*1.2)*FMath::Square(Core/91.));
    return true;
}
