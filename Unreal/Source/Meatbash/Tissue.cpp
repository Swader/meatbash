#include "Simulation.h"
#include "ContactHull.h"
#include "Chaos/Box.h"
#include "LimbMotion.h"
#include "BearingPatch.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "Async/ParallelFor.h"
#include "Engine/OverlapResult.h"
#include "PhysicsEngine/BodySetup.h"
#include "PhysicsEngine/ConvexElem.h"

namespace
{
constexpr int NX=9, NY=9, NZ=7, Layer=NX*NY, Nodes=Layer*NZ;
constexpr double Cell=.41;
const V GridOrigin(-4*Cell,-4*Cell,-.14);
V Centre(int i) {
    return GridOrigin+V(i%NX,(i/NX)%NY,i/Layer)*Cell;
}
}

// Solve the displacement relative to the animated rest pose. Adjacent cells
// exchange forces, while the fascia tethers each cell to its local muscle.
void FTissue::Strike(V At,V Outward,double Speed)
{
    if(Offsets.IsEmpty()) {
        Offsets.Init(V::ZeroVector,Nodes);
        Rates=Offsets;
        Force=Offsets;
    }
    for(int i=0;i<Nodes;i++) {
        const V Diff=Centre(i)-At;
        const double Side=Diff|Outward;
        V Radial=Diff-Outward*Side;
        double Weight=FMath::Square(FMath::Max(0.,1.-Diff.SizeSquared()/1.48));
        // Pressure drives the neighboring material outward. A tensile
        // load draws the gripped patch in the direction of the strand.
        if(Speed<0) Rates[i]-=Outward*(Weight*Speed);
        else Rates[i]+=(Radial*1.67-Outward*(1.+Side*.45))*Weight*Speed;
    }
    Awake=true;
}

// The fibre springs resist stretch but a transverse impulse can still
// turn a cell inside out. Before the predicted local density triples,
// reflect only its closing velocity about the signed volume gradient.
// The four gradient vectors sum to zero and exert no net torque.
// Equal nodal mass makes this reflection preserve kinetic energy.
static void BraceTissueCell(const TArray<V>& Shift,TArray<V>& Speed,double Dt,V* Predicted,int a,int sx,int sy,int sz)
{
    const int b=a+sx,c=a+sy*NX,d=a+sz*Layer,Sign=sx*sy*sz;
    const V SideX=V::ForwardVector*(sx*Cell),SideY=V::RightVector*(sy*Cell),SideZ=Up*(sz*Cell);
    const V PX=SideX+Predicted[b]-Predicted[a];
    const V PY=SideY+Predicted[c]-Predicted[a];
    const V PZ=SideZ+Predicted[d]-Predicted[a];
    if(Sign*(PX|(PY^PZ))>Cell*Cell*Cell/3.) return;
    const V X=SideX+Shift[b]-Shift[a];
    const V Y=SideY+Shift[c]-Shift[a];
    const V Z=SideZ+Shift[d]-Shift[a];
    const V U=Speed[b]-Speed[a],W=Speed[c]-Speed[a],R=Speed[d]-Speed[a];
    const V B=Y^Z,C=Z^X,D=X^Y,A=-B-C-D;
    const double Rate=(B|U)+(C|W)+(D|R);
    if(Sign*Rate>=0.) return;
    const double Weight=A.SizeSquared()+B.SizeSquared()+C.SizeSquared()+D.SizeSquared();
    if(Weight<=1.e-12) return;
    const double Impulse=-2.*Rate/Weight;
    Speed[a]+=A*Impulse;
    Speed[b]+=B*Impulse;
    Speed[c]+=C*Impulse;
    Speed[d]+=D*Impulse;
    for(int q:{a,b,c,d}) Predicted[q]=(Shift[q]+Speed[q]*Dt).GetClampedToMaxSize(.63);
}

void FTissue::Step(double Delta)
{
    if(!Awake) return;
    double MaxRate=0;
    for(double Left=Delta;Left>0;Left-=.008) {
        double Dt=FMath::Min(Left,.008);
        for(int i=0;i<Nodes;i++) Force[i]=Offsets[i]*-119.-Rates[i]*8.6;
        auto Spring=[&](int a,int b,V N) {
            const V D=Offsets[b]-Offsets[a], U=Rates[b]-Rates[a];
            V Pull=D*34.+N*(74*(D|N))+U*.64;
            Force[a]+=Pull;
            Force[b]-=Pull;
        };
        for(int i=0;i<Nodes;i++) {
            if(i%NX+1<NX) Spring(i,i+1,V::ForwardVector);
            if((i/NX)%NY+1<NY) Spring(i,i+NX,V::RightVector);
            if(i+Layer<Nodes) Spring(i,i+Layer,Up);
        }
        V Predicted[Nodes];
        bool LoadedCell=false;
        for(int i=0;i<Nodes;i++) {
            Rates[i]+=Force[i]*Dt;
            Predicted[i]=(Offsets[i]+Rates[i]*Dt).GetClampedToMaxSize(.63);
            // With every predicted offset inside Cell/12, each link
            // changes by at most Cell/6. Even the smallest singular
            // value then exceeds 1-sqrt(3)/6 in units of cell width.
            if(!LoadedCell&&Predicted[i].SizeSquared()>FMath::Square(Cell/12.))
                LoadedCell=true;
        }
        // All valid signed edge triples at a node give the material
        // derivatives at the eight corners of the incident cells.
        if(LoadedCell) for(int i=0;i<Nodes;++i) {
            const int x=i%NX,y=(i/NX)%NY,z=i/Layer;
            const int x0=x?-1:1,x1=x+1<NX?1:-1;
            const int y0=y?-1:1,y1=y+1<NY?1:-1;
            const int z0=z?-1:1,z1=z+1<NZ?1:-1;
            auto SpanSq=[&](int Lo,int Hi) {
                return FMath::Max(V::DistSquared(Predicted[i],Predicted[i+Lo]),
                    V::DistSquared(Predicted[i],Predicted[i+Hi]));
            };
            // If each triple has Frobenius strain <= 1/2, then the
            // smallest possible determinant is (1-1/sqrt(12))^3 > 1/3.
            if(SpanSq(x0,x1)+SpanSq(y0*NX,y1*NX)+SpanSq(z0*Layer,z1*Layer)<=.25*Cell*Cell) continue;
            for(int sz=z0;sz<=z1;sz+=2) for(int sy=y0;sy<=y1;sy+=2)
                for(int sx=x0;sx<=x1;sx+=2) BraceTissueCell(Offsets,Rates,Dt,Predicted,i,sx,sy,sz);
        }
        for(int i=0;i<Nodes;i++) {
            Offsets[i]=Predicted[i];
            MaxRate=FMath::Max(MaxRate,Offsets[i].SizeSquared()*119+Rates[i].SizeSquared());
        }
    }
    if(MaxRate<.00031) {
        Awake=false;
        Offsets.Init(V::ZeroVector,Nodes);Rates=Offsets;
    }
}

V FTissue::Sample(V P) const
{
    if(!Awake) return V::ZeroVector;
    const V T=(P-GridOrigin)/Cell;
    int x=FMath::Clamp(FMath::FloorToInt(T.X),0,NX-2),y=FMath::Clamp(FMath::FloorToInt(T.Y),0,NY-2),z=FMath::Clamp(FMath::FloorToInt(T.Z),0,NZ-2);
    int i=x+y*NX+z*Layer;
    V U=(T-V(x,y,z)).BoundToBox(V::ZeroVector,V(1));
    auto Pair=[&](int j){return FMath::Lerp(Offsets[j],Offsets[j+1],U.X);};
    return FMath::Lerp(FMath::Lerp(Pair(i),Pair(i+NX),U.Y),FMath::Lerp(Pair(i+Layer),Pair(i+Layer+NX),U.Y),U.Z);
}


// Three loaded steps at the measured 11 radii/s, split into the same
// total dose at other rates. Inspect each spring substep independently
// of the surface solve. The comparison includes spring and damper work.
bool CheckLoadedTissueCells()
{
    bool Valid=true;
    for(int Hz:{24,60,120}) for(V Axis:{Up,-Up,V(.6,0.,.8),-V(.6,0.,.8),V::RightVector}) {
        FTissue Field;
        const bool Light=Axis==V::RightVector;
        const int Bursts=FMath::RoundToInt(Hz/8.);
        const double Dose=(Light?1.5:33.)/Bursts;
        double Minimum=1.,Linear=0.,Angular=0.,Energy=0.,Motion=0.;
        TArray<V> Before,FreeSpeed;
        for(int Step=0;Step<2*Bursts;++Step) {
            if(Step<Bursts) Field.Strike(Up+Axis*.75,Axis,Dose);
            for(double Left=1./Hz;Left>1.e-10;Left-=.008) {
                const double Dt=FMath::Min(.008,Left);
                Before=Field.Offsets;
                FreeSpeed=Field.Rates;
                Field.Step(Dt);
                V Impulse(0.),Moment(0.);
                double Added=0.;
                for(int i=0;i<Nodes;++i) {
                    const V Free=FreeSpeed[i]+Field.Force[i]*Dt;
                    const V Change=Field.Rates[i]-Free;
                    Impulse+=Change;
                    Moment+=(Centre(i)+Before[i])^Change;
                    Added+=Field.Rates[i].SizeSquared()-Free.SizeSquared();
                    if(Light) Valid&=Change.SizeSquared()<1.e-20;
                    Motion=FMath::Max(Motion,Field.Offsets[i].SizeSquared());
                    if(i%NX+1==NX||(i/NX)%NY+1==NY||i+Layer>=Nodes) continue;
                    for(int Corner=0;Corner<8;++Corner) {
                        const int a=i+(Corner&1)+(Corner&2?NX:0)+(Corner&4?Layer:0);
                        auto Link=[&](int Jump,int Bit) {
                            const int Sign=Corner&Bit?-1:1;
                            const int b=a+Sign*Jump;
                            return (Centre(b)-Centre(a)+Field.Offsets[b]-Field.Offsets[a])*(Sign/Cell);
                        };
                        Minimum=FMath::Min(Minimum,Link(1,1)|(Link(NX,2)^Link(Layer,4)));
                    }
                }
                Linear=FMath::Max(Linear,Impulse.Size());
                Angular=FMath::Max(Angular,Moment.Size());
                Energy=FMath::Max(Energy,FMath::Abs(Added));
            }
        }
        const double Dent=Field.Sample(Up+Axis*.75).Size();
        Field.Step(1.5);
        const double Rest=Field.Sample(Up+Axis*.75).Size();
        UE_LOG(LogTemp,Display,TEXT("Tissue cell %d Hz %s min %.5f linear %.9f spin %.9f kinetic %.9f dent %.5f rest %.5f"),
            Hz,*Axis.ToCompactString(),Minimum,Linear,Angular,Energy,Dent,Rest);
        Valid&=Minimum>0.&&Linear<1.e-8&&Angular<1.e-8&&Energy<1.e-7&&
            Motion>1.e-5&&Motion<=FMath::Square(.63)+1.e-9&&Rest<.02;
    }
    return Valid;
}

// The elbow can contract before the distal mass reaches its new rest
// length. Carry that mass along the withdrawal only. The receiver can
// still drive the wrist back immediately and can never tow it outward.
V FTendon::Withdraw(V Drive,V Seat,double Rate,double Dt)
{
    // DrawRate is inward motion relative to the socket. Carry both ends
    // of the previous spring at its incoming velocity. The current seat
    // still arrests the wrist immediately if the shoulder advances.
    const V Carry=Speed[0]*Dt;
    const V Before=LastDrive+Carry;
    LastDrive=Drive;
    const V Travel=Seat-Drive;
    const V Axis=Travel.GetSafeNormal();
    const double Available=FMath::Min(Travel.Size(),(P[Segments]+Carry-Drive)|Axis);
    if(!Active||Available<=0.) {
        DrawRate=V::ZeroVector;
        return Drive;
    }
    // Same spring as the neighbouring links. Sweep its rest point
    // between commands, with the charged mass of the outgoing stroke.
    const double Start=FMath::Clamp((Before-Drive)|Axis,0.,Available);
    const int Steps=FMath::Max(1,FMath::CeilToInt(Dt*180.));
    const double H=Dt/Steps;
    double Lag=Available,SpeedIn=FMath::Min(0.,DrawRate|Axis);
    for(int i=1;i<=Steps;++i) {
        const double Rest=Start*(1.-double(i)/Steps);
        SpeedIn+=H*Rate*(LinkSpring*Rate*(Rest-Lag)-LinkDamping*SpeedIn);
        Lag+=H*SpeedIn;
    }
    DrawRate=Lag>0.?Axis*SpeedIn:V::ZeroVector;
    return Drive+Axis*FMath::Clamp(Lag,0.,Available);
}

// The hand is collision driven at its tip and attached at its root.
// The muscle between them has its own inertia. A short inextensible
// chain caps the distance it can carry a load behind the moving tip.
void FTendon::Advance(V Root,V Tip,V Outlet,double Radius,double Stretch,double Compression,double Gravity,double Unloaded,double Dt,
    double Brace,double Pad,double Shortening,bool FreeReturn)
{
    const V D=Tip-Root;
    const V Axis=D.GetSafeNormal(1.e-6,V::ForwardVector);
    const bool Start=!Active||V::DistSquared(P[0],Root)>Radius*Radius*9;
    if(!Start&&Dt>0.&&(FreeReturn||!DrawRate.IsNearlyZero())) {
        // The returning wrist also shortens the loaded chain. Count
        // only inward draw that actually closed the shoulder chord.
        // The link spring can store at most v / sqrt(k) of travel.
        // The same closure may already be in the shoulder's coast.
        const double ClosingRate=(V::Dist(P[0],P[Segments])-D.Size())/Dt;
        // A miss has no resisting surface. The actual change in reach
        // then measures the entire draw, even while the arm is long.
        const double TakeUpSpeed=FreeReturn?ClosingRate:FMath::Min(ClosingRate,-(DrawRate|Axis));
        Shortening=FMath::Max(Shortening,TakeUpSpeed/FMath::Sqrt(LinkSpring));
    }
    const V Across=(Up^Axis).GetSafeNormal(1.e-6,V::RightVector);
    const double Arrest=(1.-Palm)*Compression;
    // When the grip opens the forearm drops out of the horizontal
    // swing plane. Gravity can bend a lateral link more than a vertical
    // one. The wrist still carries the velocity it had at release.
    const V Weight=V::VectorPlaneProject(Up,Axis)*(Gravity/980.);
    const double Rest=Radius*(1.94+.224*Compression);
    const double Span=D.Size();
    // At fixed muscle mass an unsupported extension moves the centre
    // of load by half the extra reach. Express that moment in shoulder
    // radii. It turns the existing fold without adding any link slack.
    const double Lever=(1.-Palm)*(1.-Brace)*.5*FMath::Max(0.,Span-Rest)/Radius;
    const V Fold=(Across*.87-(Axis^Across)*(.49+.84*Arrest)-Weight*(1.93*Unloaded+Lever)).GetSafeNormal();
    const double Opening=FMath::SmoothStep(.11,1.63-.77*Palm,Span/Radius);
    // Material is paid out of the mantle through a flexed elbow. The
    // joint opens as the tip reaches full extension. Under resistance
    // the medial joint carries the slack instead of narrowing the wrist.
    const double Reach=FMath::SmoothStep(.48,2.24,Span/Radius);
    // With a high load the elbow must yield enough to seat the
    // proximal muscle into the chest. Let the forward stroke straighten
    // the joint while the grip retains a lever against gravity.
    // The elbow takes up slack as a two-link joint. The straight
    // configuration is the last part of the stroke, not its first.
    // A missed wrist feeds its length back into the chest. The elbow
    // stores the spring travel above, but has no receiver holding out
    // the rest of the arm as the socket draws the muscle back in.
    const double Slack=FreeReturn?0.:FMath::Max(0.,Rest*Rest-(Shortening>0.?FMath::Square(D.Size()+Shortening):D.SizeSquared()));
    // The wrist stops first. The shoulder travels on under its own
    // inertia. Preserve the paid-out length of both halves as their
    // chord shortens, even on a stroke longer than the resting arm.
    const double FoldArea=Shortening*(2.*D.Size()+Shortening)*.25;
    const double FreeBend=FMath::Min(.71*Radius,
        FMath::Sqrt(FoldArea+.17*Slack+FMath::Square(Radius*(.34-.11*Reach-.07*Stretch+.25*Compression+.19*Arrest))));
    // At full bearing the thrust line must stay inside the pressure
    // core of a circular pad. With a linear pressure gradient the far
    // edge unloads at I/(area*radius) = radius/4. Brace the tendon
    // itself so its inertia and link lengths carry the change.
    const double Bend=Opening*FMath::Lerp(FreeBend,FMath::Min(FreeBend,.25*Pad),Brace);
    // Beyond resting reach the opposing muscle pulls the elbow off
    // the thrust line. For two links of paid length span + extra,
    // the extra squared rise is ((span + extra)^2 - span^2) / 4.
    // Use only the compliance of the extended section. This changes
    // the spring load, never the length allowed by the link solve.
    constexpr double Compliance=.03;
    const double Extra=Compliance*FMath::Max(.0,Span-Rest);
    const double Rise=FMath::Min(.71*Radius,FMath::Sqrt(FreeBend*FreeBend+.25*Extra*(2.*Span+Extra)));
    const V Flexion=Fold*((Rise-FreeBend)*Opening*(1.-Brace)*(1.-Palm));
    const V Elbow=Root+D*.456+Fold*Bend;
    const V Joint=D*.54;
    const double Depth=FMath::Max(.0,D|Outlet);
    const V Leave=Outlet*(Depth*.53)+V::VectorPlaneProject(D,Outlet)*.08;
    V Target[Segments+1];
    for(int i=0;i<=Segments;i++) {
        const double U=double(i)/Segments;
        Target[i]=U<.5?FMath::CubicInterp(Root,Leave,Elbow,Joint,U*2.):
            FMath::CubicInterp(Elbow,Joint,Tip,Tip-Elbow,U*2.-1.);
    }
    if(Start) {
        for(int i=0;i<=Segments;i++) {P[i]=Target[i];Speed[i]=V::ZeroVector;}
        for(int i=1;i<Segments;i++) LastRest[i-1]=Target[i];
        Active=true;
    }
    const V Prev=P[Segments],Base=P[0];
    Speed[0]=(Root-Base)/FMath::Max(.0001,Dt);
    Speed[Segments]=(Tip-Prev)/FMath::Max(.0001,Dt);
    // Carry the embedded fibres with their origin. The free elbow
    // retains its momentum when the body lunges faster than the hand.
    const V Carry=Root-Base;
    const int Steps=FMath::Max(1,FMath::CeilToInt(Dt*180.));
    const double H=FMath::Max(.0001,Dt/Steps);
    // Measure both spring stretch and damping in the shoulder frame.
    // The target is at the end of the substep. The free links are
    // still at its start, and their stored speed excludes the part
    // transported directly by the insertion below.
    const V ShoulderStep=Carry/Steps;
    V Follow[Segments],CarriedSpeed[Segments];
    for(int i=1;i<Segments;i++) {
        Follow[i]=Carry*((1.-FMath::SmoothStep(.0,.51,double(i)/Segments))/Steps);
        CarriedSpeed[i]=(ShoulderStep-Follow[i])/H;
    }
    for(int n=1;n<=Steps;n++) {
        V Old[Segments+1];
        Old[0]=P[0];
        Old[Segments]=P[Segments];
        const double Phase=double(n)/Steps;
        P[0]=FMath::Lerp(Base,Root,Phase);
        P[Segments]=FMath::Lerp(Prev,Tip,Phase);
        // The elbow unloads over the same interval as the two ends.
        // Each constraint pass must see the same paid-out length.
        double Link[Segments];
        // Parallel cords tie the forearm to the moving elbow and
        // wrist. Shortening can rotate the entire forearm, but must
        // not buckle its middle into a second hinge. All free links
        // are still at the start of this step, including the elbow.
        constexpr int Hinge=Segments/2;
        // The two cords and the rest spring share the existing link
        // damping in proportion to stiffness. Cord strain is relative
        // to the moving forearm, so restore the elbow's carried motion.
        constexpr double CordDamping=LinkDamping*(2./3.);
        const V ElbowSpeed=Speed[Hinge]+Follow[Hinge]/H;
        V Cords[Segments];
        for(int i=1;i<=Hinge;i++) Cords[i]=V::ZeroVector;
        for(int i=Hinge+1;i<Segments;++i) {
            const double Along=double(i-Hinge)/(Segments-Hinge);
            const V Straight=FMath::Lerp(P[Hinge],Old[Segments],Along);
            const V StraightSpeed=FMath::Lerp(ElbowSpeed,Speed[Segments],Along);
            Cords[i]=(Straight-P[i])*(2.*LinkSpring)+(StraightSpeed-Speed[i])*CordDamping;
            // The prescribed wrist takes the remaining share.
            Cords[Hinge]-=Cords[i]*(1.-Along);
        }
        V LastJoint=P[0];
        for(int i=1;i<Segments;i++) {
            Old[i]=P[i];
            const V JointAt=FMath::Lerp(LastRest[i-1],Target[i],Phase);
            Link[i-1]=V::Dist(LastJoint,JointAt)*(1.+Compliance);
            LastJoint=JointAt;
            const double Stiffness=i==Segments/2?3180.:LinkSpring;
            const double Load=Gravity*FMath::Lerp(.396,1.,Unloaded);
            // A small arm can ride faster than it can flex. Limit only
            // its motion relative to the shoulder, also after projection.
            const V Relative=Speed[i]-CarriedSpeed[i];
            const double Drag=i>Hinge?LinkDamping-CordDamping:LinkDamping;
            const double U=double(i)/Segments;
            const V Force=(JointAt-P[i]-ShoulderStep+Flexion*(4.*U*(1.-U)))*Stiffness-Relative*Drag-Up*Load+Cords[i];
            Speed[i]=CarriedSpeed[i]+(Relative+H*Force).GetClampedToMaxSize(Radius*34);
        }
        Link[Segments-1]=V::Dist(LastJoint,P[Segments])*(1.+Compliance);
        for(int i=1;i<Segments;i++) {
            P[i]+=H*Speed[i]+Follow[i];
            Old[i]+=Follow[i];
        }
        for(int pass=0;pass<6;pass++) {
            for(int j=0;j<Segments;j++) {
                int i=pass%2?j:Segments-1-j;
                V Delta=P[i+1]-P[i];
                double Excess=Delta.Size()-Link[i];
                if(Excess<=0) continue;
                V Correction=Delta.GetSafeNormal()*Excess;
                if(i>0) P[i]+=Correction*(i+1==Segments?1.:.5);
                if(i+1<Segments) P[i+1]-=Correction*(i==0?1.:.5);
            }
        }
        // A tendon cannot fold back through its insertion. Project the
        // first three links onto a widening cone, with the actual base
        // normal and the current distance to the resisting hand.
        const double Forward=FMath::Max(.0,(P[Segments]-P[0])|Outlet);
        double Prior=0.;
        for(int i=1;i<=3;i++) {
            const V Offset=P[i]-P[0];
            const double Height=FMath::Clamp(Offset|Outlet,Prior+Forward*.086,Forward*i*.151);
            const V Side=V::VectorPlaneProject(Offset,Outlet);
            const double ReachLimit=Height*(.079+.107*i*i)+Radius*.013*i;
            P[i]=P[0]+Outlet*Height+Side.GetClampedToMaxSize(ReachLimit);
            Prior=Height;
        }
        for(int i=1;i<Segments;i++)
            Speed[i]=CarriedSpeed[i]+((P[i]-Old[i])/H-CarriedSpeed[i]).GetClampedToMaxSize(Radius*36);
    }
    for(int i=1;i<Segments;i++) LastRest[i-1]=Target[i];
}

V FTendon::At(double U) const
{
    double T=FMath::Clamp(U,0.,1.)*Segments;
    int i=FMath::Min(Segments-1,FMath::FloorToInt(T));
    const V& A=P[i];
    const V& B=P[i+1];
    V In=(B-P[FMath::Max(i-1,0)])*.5;
    V Out=(P[FMath::Min(i+2,Segments)]-A)*.5;
    return FMath::CubicInterp(A,In,B,Out,T-i);
}

V FCreature::Socket(const TArray<int32>& Rim) const
{
    V Center=V::ZeroVector;
    for(int i:Rim) Center+=Pose[i];
    return Hide->GetComponentTransform().TransformPosition(Center/Rim.Num());
}

void FCreature::SkinJoin(int Index,double S,FVector2D& UV,FVector2D& Grain,FColor& Color,FProcMeshTangent& Tangent) const
{
    const auto& Rim=Hide->GetProcMeshSection(0)->ProcVertexBuffer[Index];
    // Deltoid fibres emerge between tongues of marbling, with the
    // length of each fold bound to the same part of the mantle.
    const double Marbling=Rim.UV1.X*6.2+Rim.UV1.Y*4.;
    const double Lobe=FMath::Sin(Marbling)+.37*FMath::Sin(Marbling*2.7+.63);
    const double Exposed=FMath::SmoothStep(.0,.655+.174*Lobe,S);
    // Keep the mantle's atlas coordinates all the way through the
    // transition. The exposed bundle has its own continuous fibre UV.
    UV=Rim.UV0;
    // The muscle scan has longitudinal fibres on V. Blending absolute
    // coordinates across unrelated UV islands caused horizontal bands.
    // Carry a single material line from each edge to the striking pad.
    const double Twist=.048*FMath::Sin(Marbling+S*4.4)*FMath::Min(1.,S*3.1);
    Grain=Rim.UV1+FVector2D(Twist,Grain.Y);
    // Stay within the padded border of each island. The independent
    // fibre coordinates continue the motion along the exposed muscle.
    UV+=FVector2D(.00083*FMath::Cos(Marbling),.0011)*FMath::Min(1.,S*3.1);
    Color.R=FMath::Lerp(double(Rim.Color.R),double(Color.R),Exposed);
    Color.G=FMath::Lerp(double(Rim.Color.G),double(Color.G),Exposed);
    Color.B=FMath::Lerp(double(Rim.Color.B),double(Color.B),Exposed);
    Color.A=FMath::RoundToInt(double(Rim.Color.A)*(1.-Exposed));
    const V Along=Hide->GetComponentTransform().TransformVectorNoScale(V(Rim.Tangent.TangentX));
    Tangent.TangentX=FMath::Lerp(Along,V(Tangent.TangentX),Exposed).GetSafeNormal(1.e-6,Along);
    if(Exposed<.5) Tangent.bFlipTangentY=Rim.Tangent.bFlipTangentY;
}

// Match each edge to the surviving triangle, including both texture
// coordinates at an atlas cut. Extra columns only duplicate shading.
// The geometric rows stay contiguous for muscles and the gliding web.
// A curved finger or feeding strand needs its own moving tangent frame.
// Use the deformed rows, including the pad pressed against the receiver.
// UV1 follows the same fibres as the mantle, independent of world length.
void FSkinStrip::PublishBundle(UProceduralMeshComponent* Mesh,int Section,int Rows,int Sides,bool Fresh)
{
    check(P.Num()==UV.Num()&&P.Num()==Grain.Num()&&P.Num()==Color.Num()&&P.Num()==N.Num());
    check(P.Num()%(Rows*Sides)==0);
    T.SetNum(P.Num());
    for(int i=0;i<P.Num();++i) {
        const int J=i%Sides,K=(i/Sides)%Rows;
        const V Circ=P[i-J+(J+1)%Sides]-P[i-J+(J+Sides-1)%Sides];
        const V Axis=P[K+1<Rows?i+Sides:i]-P[K?i-Sides:i];
        const V Normal=(Circ^Axis).GetSafeNormal(1.e-6,N[i]);
        N[i]=(Normal|N[i])<0.?-Normal:Normal;
        T[i]=FProcMeshTangent(Circ.GetSafeNormal(1.e-6,V::RightVector),false);
    }
    if(Fresh) Mesh->CreateMeshSection(Section,P,Indices,N,UV,Grain,{},{},Color,T,false);
    else Mesh->UpdateMeshSection(Section,P,N,UV,Grain,{},{},Color,T);
}

void FSkinStrip::Join(const FCreature& G,const FScan& D,int Site,int Base,int Rows,int Neck,bool New)
{
    const auto& Rim=D.Rims[Site];
    const auto& Band=D.Insertions[Site];
    const int Pitch=Rim.Num();
    const int Extra=P.Num();
    auto Bind=[&](int At,int Source,int Row) {
        G.SkinJoin(Source,double(Row)/Neck,UV[At],Grain[At],Color[At],T[At]);
        if(!Row) N[At]=G.Hide->GetComponentTransform().TransformVectorNoScale(G.Normals[Source]);
    };
    for(const FIntPoint& Split:Band.Splits) {
        for(int i=0;i<Rows;i++) {
            const int From=Base+i*Pitch+Split.X;
            P.Add(V(P[From]));N.Add(V(N[From]));
            UV.Add(FVector2D(UV[From]));Grain.Add(FVector2D(Grain[From]));
            Color.Add(FColor(Color[From]));T.Add(FProcMeshTangent(T[From]));
            Bind(P.Num()-1,Split.Y,i);
        }
    }
    ParallelFor(TEXT("BindSkinRing"),Rows,FMath::Max(4,960/Pitch),[&](int i) {
        for(int j=0;j<Pitch;j++) Bind(Base+i*Pitch+j,Rim[j],i);
    });
    if(!New) return;
    auto Corner=[&](int Row,int Column) {
        return Column<Pitch?Base+Row*Pitch+Column:Extra+(Column-Pitch)*Rows+Row;
    };
    for(int i=1;i<Rows;i++) for(const FIntPoint& Pair:Band.Strip) {
        const int A=Corner(i-1,Pair.X),B=Corner(i-1,Pair.Y);
        const int C=Corner(i,Pair.X),E=Corner(i,Pair.Y);
        Indices.Append({A,C,B,B,C,E});
    }
}

// Fit a moving elliptical section to the whole lip. A least squares
// first harmonic keeps the tilt, lateral bulge and handedness of the
// loaded muscle, while removing backward edges from the decimated cut.
// Higher harmonics carry the large folds onto the exposed fibres.
static void SpreadLip(const TArray<int32>& Ring,const FScan::FInsertion& Band,TArray<V>& Pose,double Engaged,bool Shoulder,V Contact,double Coupling,double LiftDrive)
{
    if(Engaged<=0.) return;
    const int Count=Ring.Num();
    V Centre=V::ZeroVector,X=V::ZeroVector,Y=V::ZeroVector;
    for(int j=0;j<Count;j++) {
        const double A=2.*PI*j/Count;
        const V& P=Pose[Ring[j]];
        Centre+=P; X+=P*FMath::Cos(A); Y+=P*FMath::Sin(A);
    }
    Centre/=Count; X*=2./Count; Y*=2./Count;
    if(LiftDrive>0.) {
        // A short upward strike can be nearly vertical from the
        // insertion even with a modest elevation from body centre.
        // Roll the actual collar before the forearm reaches its stop.
        const V Outlet=(X^Y).GetSafeNormal(1.e-6,V::ForwardVector);
        const V ToPad=Contact-Centre;
        const double Depth=FMath::Max(.081,ToPad|Outlet);
        const double Overhang=V::VectorPlaneProject(ToPad,Outlet).Size()-FBearingPatch::WristWidth(Depth,1.);
        const double Breadth=FMath::Max(.001,.5*(X.Size()+Y.Size()));
        Coupling=FMath::Max(Coupling,LiftDrive*FMath::SmoothStep(.0,Breadth,Overhang));
    }
    if(Coupling>0.) {
        // Find the two principal radii of the loaded insertion. A
        // shoulder rolling over its planted elbow can fold the short
        // axis right through the arm. The tensioned bundle still needs
        // a cross section to carry the wrist. Feed that opening from
        // the adjacent collar, keeping the long axis and fibre phase.
        const double Angle=.5*FMath::Atan2(2.*(X|Y),X.SizeSquared()-Y.SizeSquared());
        const double C=FMath::Cos(Angle),S=FMath::Sin(Angle);
        const V Major=X*C+Y*S;
        const V Minor=Y*C-X*S;
        const double Long=Major.Size();
        if(Long>1.e-5) {
            const V Along=Major/Long;
            const V Force=(Contact-Centre).GetSafeNormal(1.e-6,V::ForwardVector);
            const V Support=((V::ForwardVector+Force)^Along).GetSafeNormal(1.e-6,Minor.GetSafeNormal());
            const double Width=Minor|Support;
            const double Draw=Coupling*(1.-FMath::SmoothStep(.25,.68,Width/Long));
            const V Braced=FMath::Lerp(Minor,Support*(.59*Long),Draw);
            X=Major*C-Braced*S;
            Y=Major*S+Braced*C;
        }
    }
    V Out=(X^Y).GetSafeNormal();
    if(Out.IsNearlyZero()) return;
    // Roll the actual aperture toward a caught wrist. If the wrist
    // backs into the shoulder, yield at the chest before the lip
    // turns through the next row of muscle.
    V Yield=V::ZeroVector;
    FQuat Roll=FQuat::Identity;
    if(Coupling>0.) {
        const V To=Contact-Centre;
        const V Retreat=-Out*FMath::Clamp(.49-(To|Out),0.,.39);
        const V Reach=(To-Retreat).GetSafeNormal(1.e-6,Out);
        Yield=Retreat*Coupling;
        const FQuat Loaded=FQuat::FindBetweenNormals(Out,FMath::Lerp(Out,Reach,.78).GetSafeNormal(1.e-6,Out));
        Roll=FQuat::Slerp(FQuat::Identity,Loaded,Coupling);

    }
    TArray<V,TInlineAllocator<256>> Shift;
    Shift.Reserve(Count);
    const int Radius=FMath::Max(2,Count/19);
    for(int j=0;j<Count;j++) {
        const double A=2.*PI*j/Count;
        const V Radial=X*FMath::Cos(A)+Y*FMath::Sin(A);
        V Fold=V::ZeroVector;
        for(int i=-Radius;i<=Radius;i++)
            Fold+=(Pose[Ring[(j+Count+i)%Count]]-Centre)*double(Radius+1-FMath::Abs(i));
        Fold/=FMath::Square(double(Radius+1));
        // The dorsal and ventral bundles emerge at different depths.
        // Stagger the insertion along the limb rather than cutting a
        // circular plane through the whole muscle.
        const double Stagger=Shoulder?.058*FMath::Sin(2.*A+.47)+.026*FMath::Cos(3.*A-.72):0.;
        const double Lift=FMath::Clamp(Fold|Out,-.09,.09);
        const double Fullness=FMath::Clamp((Radial|Fold)/FMath::Max(1.e-6,Radial.SizeSquared()),.72,1.28);
        // Carry three unequal muscle heads from the breast onto the
        // limb. The deeper cleft follows the lower edge of the extensor.
        const double Ridge=Shoulder?.112*FMath::Cos(3.*A-.73)+.071*FMath::Cos(2.*A+1.48)
            -.068*FMath::Square(FMath::Max(0.,FMath::Cos(5.*A+.18))):0.;
        const V Goal=Centre+Radial*(.29+.71*Fullness+Ridge)+Out*(.63*Lift+Stagger);
        // A shrinking wrist still needs a continuous circumference.
        // Settle toward the resting depth of each fold as the lip closes,
        // keeping neighbours ordered around the socket until it seals.
        const V Source=Pose[Ring[j]];
        const V Home=Shoulder?Centre+Radial*Fullness+Out*Lift:Source;
        Shift.Add(FMath::Lerp(Home,Centre+Yield+Roll.RotateVector(Goal-Centre),Engaged)-Source);
    }
    Centre+=Yield;
    Out=Roll.RotateVector(Out);
    for(const auto& Point:Band.Collar)
        Pose[Point.Vertex]+=Shift[Point.Sample]*Point.Influence;
    if(Shoulder) for(const auto& Point:Band.Collar) {
        if(!Point.Distance) continue;
        V& SkinPoint=Pose[Point.Vertex];
        const V Edge=Pose[Ring[Point.Sample]];
        // Transfer displacement back into the mantle along the grain.
        // A fold next to the aperture must trail the lip as it advances.
        const double Height=(SkinPoint-Edge)|Out;
        const double Bias=Point.Distance*.51;
        const double Slide=FMath::Max(0.,Height+Bias);
        const double BandWidth=1.-FMath::Square(1.-Point.Influence);
        SkinPoint-=Out*(Slide*Engaged*BandWidth);
        // Share the tangent plane with the first stretch of upper arm.
        // Leave the distal end of the fan anchored in the surrounding back.
        const V Radial=V::VectorPlaneProject(Edge-Centre,Out).GetSafeNormal();
        const double Along=FMath::Max(0.,(Edge-SkinPoint)|Out);
        const double Rise=(SkinPoint-Edge)|Radial;
        const double Slope=.08+.15*FMath::Sin(3.*Point.Sample*(2.*PI/Count)-.73);
        SkinPoint+=Radial*(FMath::Clamp(Along*Slope-Rise,-.147,.147)*Engaged*BandWidth*.81);
    }
}


// Preserve each transverse sleeve of muscle while its centre follows
// the moving leg. The foot can stay flat on the ground as the tibia
// rolls above it. A weighted bend alone shears the narrow section.
static void BendCalf(const FScan& D,TArray<V>& Pose,int Leg,TFunctionRef<V(int,V)> Constrain)
{
    const auto& Fibres=D.Calves[Leg];
    if(Fibres.IsEmpty()) return;
    constexpr int Count=7;
    V Bind[Count]{},Loaded[Count]{};
    double Sum[Count]{};
    for(const auto& Sample:Fibres) {
        const int i=Sample.Vertex;
        const int At=Sample.Section;
        const double U=Sample.Fraction;
        Bind[At]+=D.P[i]*(1.-U);
        Bind[At+1]+=D.P[i]*U;
        Loaded[At]+=Pose[i]*(1.-U);
        Loaded[At+1]+=Pose[i]*U;
        Sum[At]+=1.-U;
        Sum[At+1]+=U;
    }
    for(int k=0;k<Count;k++) {
        if(Sum[k]<=0.) return;
        Bind[k]/=Sum[k];Loaded[k]/=Sum[k];
    }
    FQuat Bend[Count];
    for(int k=0;k<Count;k++) {
        // A compressed ankle can double a single narrow slice back on
        // itself. Fit its axis across a calf diameter so successive
        // sections turn together instead of pinching the intervening fold.
        const int A=FMath::Max(0,k-2),B=FMath::Min(Count-1,k+2);
        const V Ref=(Bind[B]-Bind[A]).GetSafeNormal(1.e-6,Up);
        const V Arc=(Loaded[B]-Loaded[A]).GetSafeNormal(1.e-6,Ref);
        Bend[k]=FQuat::FindBetweenNormals(Ref,Arc);
    }
    for(const auto& Sample:Fibres) if(Sample.Influence>0.) {
        const int i=Sample.Vertex;
        const int At=Sample.Section;
        const auto Section=[&](int k) {return Loaded[k]+Bend[k].RotateVector(D.P[i]-Bind[k]);};
        const V Skin=FMath::Lerp(Section(At),Section(At+1),double(Sample.Fraction));
        Pose[i]=Constrain(i,FMath::Lerp(Pose[i],Skin,double(Sample.Influence)));
    }
}

void FScan::SettleCalf(TArray<V>& Surface,TArray<V>& Prior,int Leg,double Limit2,bool Open,
                       TFunctionRef<V(int,V)> Constrain) const
{
    const auto& Rings=Calves[Leg];
    for(const auto& Sample:Rings) if(Sample.Influence>0.) Prior[Sample.Vertex]=Surface[Sample.Vertex];
    BendCalf(*this,Surface,Leg,Constrain);
    // Test the whole bend first. Two neighbours opening together
    // spend no draw. Only shorten a local stroke that would leave a
    // fibre overdrawn. An already strained link may always shorten.
    for(const auto& Sample:Rings) if(Sample.Influence>0.) {
        const int i=Sample.Vertex;
        Surface[i]=FLimbMotion::ReleaseSeat(Prior[i],Surface[i],[&](auto Allow) {
            for(int k=StretchOffset[i];k<StretchOffset[i+1];++k) {
                const auto& Link=StretchEdges[k];
                const int j=Link.Vertex;
                if(!(Open?Link.Open:Link.Closed)||Bones[j].R!=Bones[i].R) continue;
                const double Span2=V::DistSquared(Surface[i],Surface[j]);
                const double Base2=Limit2*Link.RestSquared+.000036;
                // The cross term in the squared reach is positive.
                if(Span2<=Base2+FMath::Square(.079)) continue;
                const double Old2=V::DistSquared(Prior[i],Surface[j]);
                if(Span2<=Old2) continue;
                const double Reach2=FMath::Square(.079+FMath::Sqrt(Base2));
                if(Span2>Reach2) Allow(Surface[j],FMath::Max(Reach2,Old2));
            }
        });
    }
}

// A vertex can travel along its material fibre by a common pressure p.
// Each oriented tetrahedron then has a cubic volume in p. Assemble that
// polynomial once and solve the scalar constraint without resampling
// the mesh. The open ends are capped at Origin, where the flow is zero.
double FScan::Pressurize(TArray<V>& Mesh,const TArray<V>& Flow,const TArray<int32>& Faces,
    V Origin,double Target,double Inward,double Outward,double* Loss)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Tissue_Pressure);
    constexpr int Batch=3072*3;
    struct FCoefficients { double A=0.,B=0.,C=0.,D=0.; };
    TArray<FCoefficients,TInlineAllocator<64>> Terms;
    Terms.SetNum((Faces.Num()+Batch-1)/Batch);
    ParallelFor(TEXT("TissueVolume"),Terms.Num(),1,[&](int k){
        FCoefficients Sum;
        const int Last=FMath::Min(Faces.Num(),(k+1)*Batch);
        for(int i=k*Batch;i<Last;i+=3) {
            const int a=Faces[i],b=Faces[i+1],c=Faces[i+2];
            const V A=Mesh[a]-Origin,B=Mesh[b]-Origin,C=Mesh[c]-Origin;
            const V X=B^C,Y=(B^Flow[c])+(Flow[b]^C),Z=Flow[b]^Flow[c];
            Sum.A-=A|X;
            Sum.B-=(A|Y)+(Flow[a]|X);
            Sum.C-=(A|Z)+(Flow[a]|Y);
            Sum.D-=Flow[a]|Z;
        }
        Terms[k]=Sum;
    });
    FCoefficients T;
    for(const auto& K:Terms) {T.A+=K.A;T.B+=K.B;T.C+=K.C;T.D+=K.D;}
    T.A-=6.*Target;
    double Pressure=0.;
    for(int i=0;i<4;i++) {
        const double Gradient=T.B+Pressure*(2.*T.C+3.*Pressure*T.D);
        if(Gradient<=1.e-6) break;
        const double Error=T.A+Pressure*(T.B+Pressure*(T.C+Pressure*T.D));
        Pressure=FMath::Clamp(Pressure-Error/Gradient,-Inward,Outward);
    }
    if(Loss) {
        const double Error=T.A+Pressure*(T.B+Pressure*(T.C+Pressure*T.D));
        *Loss=FMath::Clamp(-Error/(6.*FMath::Max(Target,1.e-6)),0.,1.);
    }
    for(int i=0;i<Mesh.Num();i++) Mesh[i]+=Flow[i]*Pressure;
    return Pressure;
}

// Work in the current skin frame. The wire and the old vertices are
// transformed into it once, including motion of the body itself.
namespace {
struct FMantleWire : FShaftSweep {
    UPrimitiveComponent* Segment;
    double Cm;
    double Stroke=0.;
    V Rail=V::ZeroVector,Normal=V::ZeroVector;
    FMantleWire(UPrimitiveComponent* Lead,const FStreet::FReceiverPose& Wire,const FTransform& Frame,double Scale)
        :FShaftSweep(FLimbMotion(Wire.Start.GetRelativeTransform(Frame),Wire.End.GetRelativeTransform(Frame)),
                     FBox(Wire.Local.Min/Scale,Wire.Local.Max/Scale)),Segment(Lead),Cm(Scale) {}

    static void ReadSkin(TArray<V>& Earlier,const FCreature& G,const FProcMeshSection& Last,const FTransform& PreviousSkin) {
        Earlier.Reserve(G.Pose.Num());
        const auto* History=G.LastPrint();
        for(int i=0;i<Last.ProcVertexBuffer.Num();++i)
            Earlier.Add(PreviousSkin.TransformPosition(FCreature::FPrint::Position(History,Last.ProcVertexBuffer,i)));
        for(const auto& Seam:G.SeamSources) Earlier[Seam.X]=Earlier[Seam.Y];
    }

    bool Press(const V (&From)[3],const V (&To)[3],const V& Core,V& Out,double& Gap,bool Incoming) {
        V LeadPoint=V::ZeroVector,Travel=V::ZeroVector;
        if(!MeetFace(From,To,Incoming,LeadPoint,Travel)) return false;
        if(!PressMantleWire(Path,Local,Cm,From,To,Core,Out,Gap)) return false;
        // Only the incoming pass carries momentum. Later passes seat
        // neighbouring triangles on the same jacket.
        if(Incoming&&!Travel.IsZero()) {
            const V End=Path.End.TransformPosition(LeadPoint);
            const double Advance=((End-Path.Start.TransformPosition(LeadPoint)-Travel)|Out)*Cm;
            if(Advance>Stroke) {
                Stroke=Advance;
                Rail=End;
                Normal=Out;
            }
        }
        return true;
    }

    void Kick(FCreature& Owner,const FTransform& Frame,double Dt,int Report) const {
        if(Stroke<=0.||Dt<=0.||!Owner.Body->IsSimulatingPhysics()||!Segment->IsSimulatingPhysics()) return;
        const V Touch=Frame.TransformPosition(Rail);
        const V Axis=Frame.TransformVectorNoScale(Normal);
        const V Relative=Segment->GetPhysicsLinearVelocityAtPoint(Touch)-Owner.Body->GetPhysicsLinearVelocityAtPoint(Touch);
        // Corrections of a trapped fold can be faster than the ankle.
        // They do not give the leg a larger stroke.
        const double Closing=FMath::Min(Stroke/Dt,(Relative|Axis)+Owner.PadSpeedLimit());
        if(Closing<=0.) return;
        const V Impulse=Exchange(Owner,Segment,Touch,Axis,Closing);
        if(Report>=0) UE_LOG(LogTemp,Display,TEXT("Loose lead %d contact %s approach %.3f cm/s recoil %.4f Ns"),
            Report,*Touch.ToCompactString(),Closing,Impulse.Size()*.01);
    }
};
}

// Same submitted paw and fresh wound as CheckSeamTrack. A runner
// brushes the outside of the paw while a moving lead sweeps its heel.
bool CheckSeamLoads(FStreet& Street,const FScan& D,const FTransform& Frame)
{
    auto& G=Street.Player;
    const auto& Last=*G.Hide->GetProcMeshSection(0);
    const bool Attached=!(G.Severed&2);
    const V Core=Frame.InverseTransformPosition(G.Pos());
    const double Cm=Frame.GetScale3D().X;
    TArray<V> Earlier;
    FMantleWire::ReadSkin(Earlier,G,Last,FTransform::Identity);
    FStreet::FReceiverPose Track;
    Track.Start=FTransform(Frame.TransformPosition(V(.72,.74,.12)));
    Track.End=FTransform(Frame.TransformPosition(V(.73,.74,.12)));
    Track.Local=FBox(V(-1.5,-1.5,-12.),V(1.5,1.5,12.));
    FMantleWire Wire(nullptr,Track,Frame,Cm);
    const V Mid=Wire.Path.End.GetLocation(),Arm=Up*Wire.Half;
    int Raw=0,Held=0;
    for(int t:D.LimbFaces[1]) {
        V From[3],Material[3],To[3];
        for(int j=0;j<3;++j) {
            const int Id=D.Index[t+j];
            From[j]=Last.ProcVertexBuffer[Id].Position;
            Material[j]=Earlier[Id];
            To[j]=G.Pose[Id];
        }
        const V Backing=JacketCore(G,D,D.Index.GetData()+t,Core,Mid-Arm,Mid+Arm,Wire.Radius);
        V Out;
        double Gap;
        Raw+=int(Wire.Press(From,To,Backing,Out,Gap,true));
        Held+=int(Wire.Press(Material,To,Backing,Out,Gap,true));
    }
    // Keep the witness away from the core and below knockdown speed.
    auto& H=Street.Crowd.AddDefaulted_GetRef();
    H.Heading=V::ForwardVector;
    H.HasPose=true;
    H.WalkStep=V(16.,5.,0.);
    H.Last=Frame.GetLocation()+V(75.,104.,84.);
    H.Body=Street.Component<UCapsuleComponent>();
    H.Body->SetCapsuleSize(28,88);
    H.Body->SetWorldLocation(H.Last);
    const float Dt=1.f/24.f;
    double Speed=0.;
    for(int Leg=0;Leg<4;++Leg) for(int Id:D.Soles[Leg]) {
        V Out;
        double Time;
        const V A=Frame.TransformPosition(Last.ProcVertexBuffer[Id].Position)+H.WalkStep-H.Last;
        const V B=Frame.TransformPosition(G.Pose[Id])-H.Last;
        Speed=FMath::Max(Speed,FPedestrian::Crossing(A,B,28.,60.,Out,Time)/Dt);
    }
    Speed*=G.PhysicalMass()/(G.PhysicalMass()+256.);
    const bool Safe=Speed>91.&&Speed<Street.Tune.KnockdownSpeed&&
        V::Dist2D(H.Last-H.WalkStep,G.Pos())>28.+G.Radius();
    const FBox Path=Last.SectionLocalBox.TransformBy(Frame)+FBox(G.Pose.GetData(),G.Pose.Num()).TransformBy(Frame);
    if(Safe) Street.StepOnCrowd(G,D,Frame,Last,Path,Dt);
    const bool Stumbled=H.Stumble>0.;
    UE_LOG(LogTemp,Display,TEXT("Seam loads attached %d wire raw %d held %d crowd raw %.2f cm/s stumble %d"),
        int(Attached),Raw,Held,Speed,int(Stumbled));
    H.Body->DestroyComponent();
    Street.Crowd.Reset();
    return Safe&&Stumbled==Attached&&Raw>0&&Held==(Attached?Raw:0);
}

// Only a live pad can guide a fold. The same bearing controls the
// local contact and the later search for a shared supporting tangent.
static const V* FoldBearing(const FScan& D,int Face,bool Embedded,const V& Heel)
{
    if(Embedded) return nullptr;
    // The ankle can steer a whole face only where it drives all three
    // corners. The chest still separates the shared calf boundary.
    for(int j=0;j<3;++j) if(D.PadInfluence(D.Index[Face+j],false)<=0.) return nullptr;
    return &Heel;
}

template<class Shape>
static void GuideCalf(const Shape& Hull,V ChestPoint,V ChestNormal,double Chest,V Heel,V& SideAxis,double& SidePlane)
{
    SideAxis=ChestNormal;
    SidePlane=(ChestPoint|ChestNormal)-Chest;
    double BestGap=FMath::Min(Chest,(Heel|ChestNormal)-SidePlane);
    double Lo=0.,Hi=1.;
    for(int j=0;j<10;++j) {
        const double U=(Lo+Hi)*.5;
        const V Probe=FMath::Lerp(ChestPoint,Heel,U);
        Chaos::FVec3 Axis;
        const double Gap=Hull.PhiWithNormal(Probe,Axis);
        const double Plane=(Probe|Axis)-Gap;
        const double Near=FMath::Min(Heel|Axis,ChestPoint|Axis)-Plane;
        if((ChestPoint|Axis)>Plane&&Near>BestGap) {
            SideAxis=Axis;SidePlane=Plane;BestGap=Near;
        }
        if(((Heel-ChestPoint)|Axis)<0.) Lo=U;
        else Hi=U;
    }
}

// TransformVector gives the carried print, the same relative transform
// as CarriedSkin with root translation removed.
static bool FoldOverdrawsPrint(FSkinPlane Plane,V Site,V OldSite,const FTransform& PriorToSkin,
    const FTransform& ToHull,double Stroke,const Chaos::FImplicitObject* Approach)
{
    const V At=ToHull.TransformPosition(Site);
    const double Lift=Plane.Height-(At|Plane.Normal);
    if(Lift<=0.) return false;
    const V Carried=PriorToSkin.TransformVector(OldSite);
    const V FromPrint=Site-Carried;
    const V Step=ToHull.InverseTransformVector(Plane.Normal*(Lift+.08));
    const double Limit2=FMath::Max(FromPrint.SizeSquared(),Stroke*Stroke)+1.e-12;
    if((FromPrint+Step).SizeSquared()<=Limit2) return false;
    if(!Approach) return true;

    // Only the incoming support can arrest translation of the body.
    // The carried point must cross the actual member under that face.
    // Leave the clearance and all motion along the face on the heel.
    const V Held=ToHull.TransformPosition(Carried);
    const V ToOld=ToHull.TransformVector(PriorToSkin.GetTranslation());
    const double Inward=ToOld|Plane.Normal;
    const double Debt=Plane.Height-(Held|Plane.Normal);
    const double Blocked=Debt-FSkinPlane::Clearance;
    if(!(Blocked>0.&&Inward>=Debt)) return true;
    Chaos::FVec3 Normal;
    if(!(Approach->PhiWithNormal(Held+ToOld*(Blocked/Inward),Normal)<=UE_KINDA_SMALL_NUMBER)) return true;
    const V Stopped=ToHull.InverseTransformVector(Plane.Normal*Blocked);
    return (FromPrint+Step-Stopped).SizeSquared()>Limit2;
}

// A free ankle and its last print can straddle a post. The ankle's
// clear path round an end does not carry the rest of the skin with it.
// Keep all three corners on the entering side if the joint solution
// overdraws even one of them and the earlier contact can pay the move.
static FSkinPlane GuidePrint(const Chaos::FImplicitObject& Hull,const FBox& Bounds,FSkinPlane Seat,
    const int32* Face,TConstArrayView<V> Pose,TConstArrayView<FProcMeshVertex> Previous,
    const FTransform& PriorToSkin,const FTransform& ToHull,double Stroke,const FLimbMotion* Moving=nullptr,
    const FCreature::FPrint* History=nullptr)
{
    auto Overdraw=[&](FSkinPlane Plane,const Chaos::FImplicitObject* Approach=nullptr) {
        for(int j=0;j<3;++j) {
            const int Id=Face[j];
            if(FoldOverdrawsPrint(Plane,Pose[Id],FCreature::FPrint::Position(History,Previous,Id),PriorToSkin,ToHull,Stroke,Approach)) return true;
        }
        return false;
    };
    if(!Overdraw(Seat)) return Seat;
    V Old[3],Aim[3];
    for(int j=0;j<3;++j) {
        const int Id=Face[j];
        Old[j]=ToHull.TransformPosition(PriorToSkin.TransformPosition(FCreature::FPrint::Position(History,Previous,Id)));
        Aim[j]=ToHull.TransformPosition(Pose[Id]);
    }
    FSkinPlane Stop;
    if(Moving) {
        // Trace the old print in the receiver's earlier frame. A loose
        // grate can slide along the paw without driving it to the far side.
        // Leave an overtaking grate to the moving contact solve.
        V From[3];
        for(int j=0;j<3;++j) From[j]=Moving->Start.InverseTransformPosition(Moving->End.TransformPosition(Old[j]));
        if(!Moving->Hold(Hull,Bounds,From,Aim,Stop)) return Seat;
        for(V Point:Old) if((Point|Stop.Normal)<Stop.Height) return Seat;
        return Overdraw(Stop)?Seat:Stop;
    }
    return HoldSkinPatch(Hull,Bounds,Old,Aim,Stop)&&!Overdraw(Stop,&Hull)?Stop:Seat;
}

// Collapse f534. The two inner corners cross the face by 1 cm. The
// previous heel path still clears the far corner of the same block.
bool CheckBuriedHeel()
{
    const V Extent(28.,8.29,28.17);
    const FBox Bounds(-Extent,Extent);
    const Chaos::TBox<Chaos::FReal,3> Hull(Bounds.Min,Bounds.Max);
    FScan Patch;
    Patch.Index={0,1,2};
    Patch.Bones.Init(FColor(6,0,0,0),3);
    Patch.Weights.Init(FColor(255,0,0,0),3);
    bool Valid=true;
    for(double Side:{-1.,1.}) {
        const V ChestPoint(-5.97,-50.97*Side,-82.81),Heel(9.03,96.76*Side,43.59);
        const V Points[3]{{-12.81,-33.80*Side,21.92},{-12.81,-7.29*Side,21.92},{-11.81,-7.29*Side,20.92}};
        Chaos::FVec3 ChestNormal,PadNormal;
        const double Chest=Hull.PhiWithNormal(ChestPoint,ChestNormal),Pad=Hull.PhiWithNormal(Heel,PadNormal);
        for(bool Mixed:{false,true}) for(bool Buried:{false,true}) {
            Patch.P.Reset();
            for(V P:Points) Patch.P.Add(P/88.);
            // Rest heights of a triangle across the upper calf during
            // the iron strike. Only one corner has any ankle weight.
            if(Mixed) {Patch.P[0].Z=.60430;Patch.P[1].Z=.59059;Patch.P[2].Z=.58291;}
            const V* Bearing=FoldBearing(Patch,0,Buried,Heel);
            Valid&=Patch.PadFace(0)&&bool(Bearing)==(!Buried&&!Mixed);
            FSkinPlane Seat{ChestNormal,(ChestPoint|ChestNormal)-Chest};
            auto Slack=[&](FSkinPlane S) {
                return FMath::Min3(Points[0]|S.Normal,Points[1]|S.Normal,Points[2]|S.Normal)-S.Height;
            };
            const FSkinPlane Toe{PadNormal,(Heel|PadNormal)-Pad};
            if(Bearing&&Slack(Toe)>Slack(Seat)) Seat=Toe;
            const double Gap=Seat.SeatFold(Hull,Bounds,Points,ChestPoint,Bearing,Slack(Seat));
            if(Gap<-.04&&Bearing) GuideCalf(Hull,ChestPoint,ChestNormal,Chest,*Bearing,Seat.Normal,Seat.Height);
            V End[3],Witness;
            double Peak=0.;
            for(int n=0;n<3;++n) {
                const double Push=Seat.Height-(Points[n]|Seat.Normal);
                End[n]=Points[n]+Seat.Normal*(Push>0.?Push+.08:0.);
                Peak=FMath::Max(Peak,V::Dist(Points[n],End[n]));
            }
            const double Cut=ProbeTriangle(Hull,End[0],End[1],End[2],Witness,0.);
            const double Room=(Heel|Seat.Normal)-Seat.Height;
            UE_LOG(LogTemp,Display,TEXT("Fold heel %.0f buried %d travel %.3f cut %.3f heel %.3f mixed %d"),
                Side,int(Buried),Peak,Cut,Room,int(Mixed));
            Valid&=Gap<-.04&&Cut<.001&&(ChestPoint|Seat.Normal)>=Seat.Height-1.e-6&&
                (Buried||Mixed?Peak>=1.&&Peak<=1.1&&End[0].Equals(Points[0],.001):Bearing&&Room>=0.);
        }
    }
    // Market display, collapse 320. Both joints see +X. The released
    // pad clears the opposite corner by .5/sqrt(2) cm. Move the whole
    // triangle inward and its first edge cuts .25 cm into the shelf
    // while all three corners stay outside the solid.
    const FBox Shelf(V(-37.5,-158.,-69.),V(37.5,158.,69.));
    const Chaos::TBox<Chaos::FReal,3> ShelfHull(Shelf.Min,Shelf.Max);
    Patch.P.Init(Up*.018,3);
    Patch.Bones.Init(FColor(3,0,0,0),3);
    for(double Side:{-1.,1.}) for(bool Crossing:{false,true}) {
        const V ChestPoint(92.53,148.51*Side,-19.18),Heel(40.,148.51*Side,-58.);
        const V* Bearing=FoldBearing(Patch,0,false,Heel);
        const V Drift=Crossing?V(.5,-.5*Side,0.):V::ZeroVector;
        V Points[3]{{-38.5,157.5*Side,-58.},{-36.5,159.5*Side,-58.},{-37.9,159.3*Side,-58.}};
        FBox Span(ForceInit);
        for(V& P:Points) {P+=Drift;Span+=P;Valid&=!Shelf.IsInsideOrOn(P);}
        Chaos::FVec3 Axis;
        const double Chest=ShelfHull.PhiWithNormal(ChestPoint,Axis);
        FSkinPlane Seat{Axis,(ChestPoint|Axis)-Chest};
        const double Slack=FMath::Min3(Points[0]|Axis,Points[1]|Axis,Points[2]|Axis)-Seat.Height;
        const double Gap=Seat.SeatFold(ShelfHull,Shelf,Points,ChestPoint,Bearing,Slack);
        V Prior[3];
        for(int j=0;j<3;++j) Prior[j]=Points[j]-Drift;
        const bool Contact=Gap<-.04&&!FSkinPlane::ClearsRim(Shelf,Prior,Points);
        const V Behind[]={-Prior[0],-Prior[1],-Prior[2]};
        Valid&=!FSkinPlane::ClearsRim(Shelf,Behind,Points);
        V Witness;
        const double Depth=ProbeTriangle(ShelfHull,Points[0],Points[1],Points[2],Witness,0.);
        double Travel=0.;
        if(Contact&&Bearing) {
            GuideCalf(ShelfHull,ChestPoint,Axis,Chest,*Bearing,Seat.Normal,Seat.Height);
            FProcMeshVertex Printed[3];
            for(int j=0;j<3;++j) Printed[j].Position=Points[j]-Drift;
            Seat=GuidePrint(ShelfHull,Shelf,Seat,Patch.Index.GetData(),Points,Printed,
                FTransform::Identity,FTransform::Identity,9.074);
            V End[3],Start[3];
            for(int j=0;j<3;++j) {
                const double Lift=Seat.Height-(Points[j]|Seat.Normal);
                Start[j]=Printed[j].Position;
                End[j]=Points[j]+Seat.Normal*(Lift>0.?Lift+.08:0.);
                Travel=FMath::Max(Travel,V::Dist(End[j],Points[j]));
            }
            FSkinPlane Check;
            Valid&=!HoldSkinPatch(ShelfHull,Shelf,Start,End,Check,0.)&&
                ProbeTriangle(ShelfHull,End[0],End[1],End[2],Witness,0.)<.001;
        }
        UE_LOG(LogTemp,Display,TEXT("Shelf corner %.0f crossing %d depth %.4f contact %d guide %.2f"),
            Side,int(Crossing),Depth,int(Contact),Travel);
        Valid&=Bearing&&Shelf.Intersect(Span)&&Contact==Crossing&&
            (Crossing?Depth>.24&&Travel>0.&&Travel<1.:Depth<.001&&Travel==0.);
    }
    // A grate shifts 0.015 cm towards a fixed pier. The unseated
    // toes fit in the gap with clearance on both sides. A full initial
    // stroke against the steel still leaves one corner inside it.
    for(double Side:{-1.,1.}) {
        const FBox Plate(V(-28.,-8.29,-28.),V(28.,8.29,28.));
        const Chaos::TBox<Chaos::FReal,3> Steel(Plate.Min,Plate.Max);
        const V Along(0.,Side,0.);
        const FLimbMotion Shift(FTransform(Along*37.27),FTransform(Along*37.255));
        const V Old[]={V(18.,Side*28.49,.5),V(18.,Side*28.49,-.5),V(19.,Side*28.65,0.)};
        FProcMeshVertex Print[3];
        V Aim[3],From[3],Held[3];
        for(int j=0;j<3;++j) {
            Print[j].Position=Old[j];
            From[j]=Shift.Start.InverseTransformPosition(Old[j]);
            Aim[j]=Old[j]+Up*2.;
        }
        constexpr double Draw=9.074;
        Aim[2]+=Along*(10.-Draw);
        const auto Near=GuidePrint(Steel,Plate,{Along,8.29},Patch.Index.GetData(),Aim,Print,
            FTransform::Identity,Shift.End.Inverse(),Draw,&Shift);
        double Furthest=-DBL_MAX;
        bool Clear=true;
        for(int j=0;j<3;++j) {
            Held[j]=Shift.End.InverseTransformPosition(Aim[j]);
            const double Gap=Near.Height-(Held[j]|Near.Normal);
            if(Gap>0.) Held[j]+=Near.Normal*(Gap+.08);
            const V End=Shift.End.TransformPosition(Held[j]);
            Furthest=FMath::Max(Furthest,End|Along);
            Clear&=(End|Along)>=28.+FSkinPlane::Clearance&&FMath::Abs(End.Z-Old[j].Z-2.)<.001;
        }
        FSkinPlane Check;
        V Mark;
        Clear&=!Shift.Hold(Steel,Plate,From,Held,Check,{},{},0.)&&
            ProbeTriangle(Steel,Held[0],Held[1],Held[2],Mark,0.)<.001;
        UE_LOG(LogTemp,Display,TEXT("Grate gap %.0f clear %d near %.3f outer %.3f"),Side,int(Clear),Near.Normal|Along,Furthest);
        Valid&=Clear&&Furthest<=28.745+.001;
    }
    // PrintAudit 376. The fixed market column caught the preceding
    // fold of triangle 40718 (28537,28552,28553). Reuse its last print
    // and both lower sole samples. Leave the first vertex carried.
    const FBox Column(V(-28.,-28.,-199.),V(28.,28.,199.));
    const Chaos::TBox<Chaos::FReal,3> Post(Column.Min,Column.Max);
    constexpr double Stroke=8.315;
    for(double Side:{-1.,1.}) for(bool Crossing:{false,true}) {
        const V Front(Side,0.,0.);
        const V Prior[3]{{29.13*Side,28.08,-131.14},{28.94*Side,-10.59,-132.79},{29.27*Side,-13.26,-134.09}};
        const V Drift(Crossing?-19.08*Side:0.,-16.27,11.03);
        const FTransform Before(-Drift);
        V Held[3],Aim[3];
        for(int j=0;j<3;++j) Aim[j]=Held[j]=Prior[j]+Drift;
        Aim[1]+=V(-9.37*Side,1.78,-4.11);
        Aim[2]+=V(-7.36*Side,1.78,-2.10);
        FSkinPlane Stop{};
        const bool Hit=HoldSkinPatch(Post,Column,Prior,Aim,Stop);
        bool Pass=Hit&&Stop.Normal.Equals(Front,.0001)&&FMath::Abs(Stop.Height-28.-FSkinPlane::Clearance)<.001;
        double Paid=0.,Draw=0.;
        bool Denied=false,Far=false;
        for(int j=0;j<3;++j) {
            const double Gap=Stop.Height-(Aim[j]|Stop.Normal);
            const V End=Aim[j]+Stop.Normal*(Gap>0.?Gap+.08:0.);
            Denied|=FoldOverdrawsPrint(Stop,Aim[j],Held[j],Before,FTransform::Identity,Stroke,&Post);
            Far|=FoldOverdrawsPrint({-Front,28.},Aim[j],Held[j],Before,FTransform::Identity,Stroke,&Post);
            // Compare to the same contact after carrying the old point.
            // Stopping the root against the post is passive. Only the
            // remaining motion along it can use the free heel stroke.
            const V Seat=Held[j]+Front*FMath::Max(0.,Column.Max.X-(Held[j]|Front));
            Draw=FMath::Max(Draw,V::Dist(End,Held[j]));
            Paid=FMath::Max(Paid,V::Dist(End,Seat));
            Pass&=Before.TransformPosition(Held[j]).Equals(Prior[j],.001)&&
                FMath::Min(Prior[j]|Front,End|Front)>=28.+FSkinPlane::Clearance-.001;
        }
        UE_LOG(LogTemp,Display,TEXT("Column print %.0f crossing %d clear %d paid %.3f draw %.3f denied %d far %d"),
            Side,int(Crossing),int(Pass),Paid,Draw,int(Denied),int(Far));
        Valid&=Pass&&Paid<=Stroke&&((Draw>Stroke)==Crossing)&&!Denied&&Far;
        if(Crossing) {
            // Same inward travel past the end of the finite column.
            const V Clear=Held[0]+V(0.,19.,0.);
            Valid&=FoldOverdrawsPrint(Stop,Clear,Clear,Before,FTransform::Identity,Stroke,&Post);
        }
    }
    return Valid;
}

// Only valid for the current physics step, through mesh publication.
struct FCreature::FLoadedSkin {
    TConstArrayView<V> FreeSurface;
    double PadDraw=0.;
    TArray<FBodyInstance*,TInlineAllocator<12>> Loose,Backing;
    bool HasContacts() const { return !Loose.IsEmpty()||!Backing.IsEmpty(); }
    V Heel[4]{};
    bool Embedded[4]{};
};

void FCreature::Deform(const FScan& D,FStreet& Street,float Dt,const FTransform* PriorFrame,
                       TConstArrayView<FSoftTread> Pressed,TConstArrayView<FTransform> PriorJoints)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Creature_Deform);
    // Keep the four observed pads and torn mask in Foot bulk order.
    // Sample after each worker join, only during a recorded Cover pose.
    const bool WatchPaws=Street.CoverRun&&Street.Review&&!Street.Stress&&Street.Frame>=49&&
        this==&Street.Player&&UsesPads()&&PriorFrame;
    double RestPaws[4]{};
    if(WatchPaws) for(int k=0;k<4;++k) RestPaws[k]=D.PadBulk(D.P,k);
    auto PawStage=[&](const TCHAR* Label) {
        if(!WatchPaws) return;
        double Spread[4]{};
        for(int k=0;k<4;++k) if(!(Severed&(1<<k))) Spread[k]=D.PadBulk(Pose,k)/RestPaws[k];
        UE_LOG(LogTemp,Display,TEXT("Foot phase %d %s mask %d cut %d ratios %.4f %.4f %.4f %.4f"),
            Street.Frame-48,Label,int(SupportMask>>6),int(Severed),Spread[0],Spread[1],Spread[2],Spread[3]);
    };
    PawStage(TEXT("target"));
    if(Tissue.Awake) {
        ParallelFor(TEXT("LoadTissue"),Pose.Num(),2048,[&](int i){Pose[i]+=Tissue.Sample(D.P[i]);});
    }
    // A pulse under intact skin. Tint along the same fibres as the
    // arm before the shoulder and wound layers take precedence. The
    // pressure and collision passes below still constrain the skin.
    if(CarriesCore) {
        const double Visible=1.-FMath::SmoothStep(19.,23.,double(Mass));
        const double Wave=FMath::Max(0.,FMath::Sin(Street.Time*8.6));
        const double Beat=Wave*Wave*(1.-Enveloped);
        for(const auto& Vein:D.Veins) {
            const int i=Vein.Vertex;
            const double Band=Vein.Weight*Visible;
            Pigment[i].A=FMath::Min<int32>(Pigment[i].A,FMath::RoundToInt(255.*(1.-Band*(.52+.46*Beat))));
            Pose[i]+=Up*(Band*.021*Beat);
        }
    }
    if(Gulp>0) {
        // The bolus travels from the closed lips up the mantle. The outer
        // folds rise ahead of it and sink directly behind it.
        V Centre=V(0,0,.98)+Throat*(Gulp*1.03)+Up*((1-Gulp)*.58);
        double Amplitude=FMath::SmoothStep(0.,.36,double(Gulp));
        for(int i=0;i<Pose.Num();i++) {
            V Offset=D.P[i]-Centre;
            double Along=Offset|Throat;
            double Distance=Offset.SizeSquared();
            if(Distance>1.3) continue;
            double Ring=FMath::Max(0.,1.-Distance/1.3);
            double Close=FMath::Max(0.,1.-Distance/.28);
            Pose[i]+=Amplitude*Ring*(D.N[i]*(.23*Ring-.52*Close)-
                (Offset-Throat*Along)*.45);
        }
    }
    // The muscle originates inside the pectoral fold. Pull the actual
    // mantle toward the wrist as the elbow opens. Keep the lip broad,
    // with an unbroken slope into the first rows of the flexor.
    const FTransform& SkinFrame=Hide->GetComponentTransform();
    for(int k=0;k<D.Rims.Num();k++) {
        const bool Forearm=k==0;
        if(Forearm?!Tendon->IsVisible():!LimbState.IsValidIndex(k-1)) continue;
        const auto& Ring=D.Rims[k];
        V Centre=V::ZeroVector;
        for(int i:Ring) Centre+=Pose[i];
        Centre/=Ring.Num();
        V Axis,Travel;
        double Aperture,Activity;
        if(Forearm) {
            Axis=FMath::Lerp(V::ForwardVector,(Centre-Up).GetSafeNormal(),.33).GetSafeNormal();
            Activity=ShoulderOpen();
            if(!Charge&&!Swing&&!Recovery) Activity=1.;
            const double PowerStroke=StrokeLoad();
            const double Reach=FMath::Max(PowerStroke,double(Load)*.58);
            const V Aim=SkinFrame.InverseTransformVectorNoScale(Strike);
            // A winding blow piles the extensor up behind the lip.
            // Advance the fan only as far as the wrist opens.
            const double Released=FMath::SmoothStep(.0,.79,Reach);
            // The sternum is supported by the front legs. Let the
            // bridge unroll from those supports instead of dragging the
            // entire socket forward at the speed of the striking knot.
            const double Elevation=FMath::SmoothStep(.04,.64,Aim.Z)*(1.-Squeeze);
            const double Wind=FMath::SmoothStep(.09,.86,double(Charge));
            const double Lift=Elevation*(.132*Wind+.279*Reach);
            Travel=Axis*(.038+.067*Released)+Aim*(.111*Reach)+Up*(.061-.089*Reach+Lift);
            // The humeral bundle fills with the stroke. When the
            // wrist folds back, the socket returns to its resting breadth.
            const double Taut=Swing>0?Reach:FMath::Max(Reach,Returning()*.87);
            // The opposed lip is the root of the same bundle as the
            // elbow. Dimension the open section from the actual volume
            // available to this sculpt. A slender mantle cannot support
            // the same broad socket as a stocky one at equal reach.
            const double Width=FMath::Clamp(FMath::Sqrt(D.RestVolume/2.58),.68,1.);
            Aperture=(UsesPads()?.318+.046*Taut:.299+.089*Taut)*Width;
            const double PalmLoad=Flexor.Palm*Activity;
            Axis=FMath::Lerp(Axis,Aim,FMath::Clamp(.51*PalmLoad,0.,.51)).GetSafeNormal(1.e-6,Axis);
            // Roll the shoulder up and back on the catch. As the
            // wrist pulls away, the socket can follow under tension.
            const double Drawn=FMath::SmoothStep(1.1,2.06,RetractFrom.Size()/Radius());
            Travel+=PalmLoad*(Aim*(-.054+.21*Drawn)+Up*(.047-.09*Drawn));
            // Share the remaining stroke with the breast and neighbouring
            // shoulder fibres. The sweep still owns the pad position.
            const double R=Radius();
            const double Room=((Pos()+RetractFrom-SkinFrame.TransformPosition(Centre))|Strike)-PadScale(Power)*R;
            Travel+=Aim*(ShoulderCoast(Room,R)/R);
        } else {
            const auto& Leg=LimbState[k-1];
            Axis=Flat(Centre).GetSafeNormal();
            const V Pull=SkinFrame.InverseTransformPosition(Leg.Hinge)-Centre;
            const double SupportLoad=FMath::Min(1.47,double(Leg.Reaction));
            const double Drive=SupportLoad*(.41+.66*CrouchDepth()+.34*Extension(Preload));
            const double Bend=FMath::Clamp(Pull.Z,-.52,.62);
            const double Lift=Form==2?.074:-.287;
            Travel=Pull.GetClampedToMaxSize(.95)*.231+Axis*(.18*Drive)+Up*(Bend*.23+Lift*Drive);
            Travel+=V::VectorPlaneProject(-SkinFrame.InverseTransformVectorNoScale(LastSpeed),Up)
                .GetClampedToMaxSize(605.)*(Drive*.00019);
            Activity=TendonCuts&(1<<(k-1))?0.:1.;
            Aperture=Form==2?.262+.067*Drive:.238+.099*Drive;
        }
        for(const auto& Point:D.Insertions[k].Region) {
            V& Pt=Pose[Point.Vertex];
            const V Local=Pt-Centre;
            const V Side=V::VectorPlaneProject(Local,Axis);
            const double Thickness=Side.Size();
            const double Splay=FMath::Clamp(Aperture-Thickness,Forearm?-.206:-.125,.247);
            const V Collar=Side*(Splay/FMath::Max(.106,Thickness))-Axis*((Local|Axis)*.61);
            Pt+=Activity*(Travel*Point.Draw+Collar*Point.Lip);
        }
    }
    // A neighbouring leg may load the same patch of mantle. Resolve the
    // joint openings once after every active muscle has contributed.
    for(int k=0;k<D.Rims.Num();k++) {
        if(k==0&&!Tendon->IsVisible()) continue;
        const double OpenAmount=k||(!Charge&&!Swing&&!Recovery)?1.:FMath::SmoothStep(.0,.68,ShoulderOpen());
        // The socket follows the wrist until its load has run down.
        // Dropping the rotation on the release frame pulled the lip
        // through a still extended hand and snapped the elbow closed.
        double Coupling=0.,LiftDrive=0.;
        if(k==0&&(this==&Street.Player||this==&Street.Rival)) {
            const double Age=Street.Time-Street.Counter.Released;
            Coupling=Street.Counter.Turning()?1.:Flexor.Palm*(1.-FMath::SmoothStep(.06,.32,Age));
            if(!Flexor.Palm&&!Street.Counter.Turning()&&RetractFrom.Z>0.) {
                // Transport the lip toward the wrist as the breast
                // comes up. Keep the same direction as it folds home.
                const double Lift=FMath::SmoothStep(.05,.61,RetractFrom.GetSafeNormal().Z);
                const double Draw=FMath::SmoothStep(.97,2.38,RetractFrom.Size()/Radius());
                const double Drive=(DrivingStroke()?1.:Returning())*(1.-Squeeze);
                Coupling=.72*Lift*Draw*Drive;
                // Bring the socket round as the pad clears the top of
                // the breast. Carry that rotation back through release.
                const double Rise=(Pos()+RetractFrom-Socket(D.Rims[k])).Z;
                LiftDrive=Drive*FMath::SmoothStep(.0,PadScale(Power)*Radius(),FMath::Min(Rise,RetractFrom.Z))*
                    FMath::SmoothStep(.97,1.+PadScale(Power),RetractFrom.Size()/Radius());
            }
        }
        V Contact=Coupling>0.||LiftDrive>0.?SkinFrame.InverseTransformPosition(Pos()+RetractFrom):V::ZeroVector;
        if(k==0&&this==&Street.Player&&!Charge&&!Swing&&!Street.Counter.Turning()) {
            // The grip carries tension even once its span fits through
            // the unloaded lip. Follow it through the throw, then take
            // pressure off with the opening guard or the returning hand.
            if(Street.Held) {
                Contact=SkinFrame.InverseTransformPosition(Street.Held->GetComponentTransform().TransformPosition(Street.GripPatch));
                Coupling=1.;
            } else if(!Flexor.GripSpan.IsNearlyZero()&&Flexor.Palm>0.) {
                Contact=SkinFrame.InverseTransformPosition(Pos()+RetractFrom);
                Coupling=Parry>0.f&&!Stun?1.-GuardRaise(Street.Tune.ParryTime,Dt):Flexor.Palm;
            }
        }
        SpreadLip(D.Rims[k],D.Insertions[k],Pose,OpenAmount,k==0,Contact,Coupling,LiftDrive);
        if(k!=0||OpenAmount<=0.) continue;
        // Transfer load through neighbouring triangles, with fixed
        // endpoints at the living edge and the spine. Alternating the
        // sweep direction avoids bias toward one side of the joint.
        for(int Pass=0;Pass<8;Pass++) for(int n=0;n<D.ShoulderFan.Num();n++) {
            const auto& Point=D.ShoulderFan[(Pass&1)?D.ShoulderFan.Num()-1-n:n];
            V Sum=V::ZeroVector;
            for(int j=Point.Start;j<Point.End;j++) Sum+=Pose[D.ShoulderNeighbours[j]];
            V& Current=Pose[Point.Vertex];
            Current=FMath::Lerp(Current,Sum/double(Point.End-Point.Start),.74*OpenAmount*Point.Influence);
        }
        for(const auto& Copy:D.ShoulderCopies) Pose[Copy.X]=Pose[Copy.Y];
    }
    // The four-legged sculpt is closed except at the striking socket.
    // Apply the material constraint before solving environmental contacts.
    // An engulfed or coiling mantle must still fit inside its receiver.
    if(UsesPads()&&!Curl&&!Squeeze&&!Enveloped) {
        const bool Extended=Tendon->IsVisible();
        const V Origin=Extended?SkinFrame.InverseTransformPosition(Socket(D.Rims[0])):Up;
        FScan::Pressurize(Pose,D.MantleFlow,Extended?D.Extended:D.Index,Origin,
            D.RestVolume-ArmVolume,.258,.135);
    }
    if(Curl>0) {
        // The spinning hide transfers its weight through a broad contact
        // patch. Keep the flattening aligned with the road as it rotates.
        const V Root=Pos();
        const double R=Radius();
        const auto Floor=Street.Trace(Root,Root-Up*R*1.3,R*.14,Body);
        if(Floor.bBlockingHit) {
            const FTransform SkinToWorld=Hide->GetComponentTransform();
            const V Heading=Dir(LastSpeed);
            const double Travel=FMath::Clamp(LastSpeed.Size2D()/1600.,0.,1.);
            const double Stop=FMath::Clamp(FMath::Abs(LastSpeed.Z)/671.,0.,1.);
            const V N=Floor.ImpactNormal;
            const double Height=(Root-Floor.ImpactPoint)|N;
            const double LoadScale=FMath::SmoothStep(0.,.61,double(Curl))*(1.-FMath::SmoothStep(R*1.06,R*1.31,Height));
            for(auto& Pt:Pose) {
                const V Radial=SkinToWorld.TransformPosition(Pt)-Root;
                const double Z=(Radial|N)+Height;
                const double Patch=LoadScale*(1.-FMath::SmoothStep(.11,1.14,Z/R));
                // The leading folds bunch up at the contact patch.
                // Redirect the displaced volume toward the rolling shoulders.
                const double Front=FMath::Clamp((Radial|Heading)/R,-1.,1.);
                const V SpreadOut=V::VectorPlaneProject(Radial,N);
                V Fold=SpreadOut*(Patch*(.37+.20*Front+.24*Stop))
                    +N*(Patch*(FMath::Max(-Z,0.)-.71*FMath::Max(Z,0.)));
                const double Crest=FMath::Max(0.,1.-FMath::Square((Z/R-.65+.24*Front)*1.78));
                Fold-=Heading*(Patch*Travel*.211*R);
                Fold+=N*(LoadScale*Crest*Travel*(.158*Front-.104*Stop)*R);
                Fold+=SpreadOut*(LoadScale*Crest*Travel*(.07+.146*Front));
                Pt+=SkinToWorld.InverseTransformVector(Fold);
            }
        }
    }
    if(Severed&&UsesPads()&&!Curl&&!Squeeze) {
        // Find the lowest surviving point after skinning and recoil. Only
        // a grounded body can load its belly. An airborne one still falls.
        const double R=Radius();
        const auto Floor=Street.Trace(Pos(),Pos()-Up*R*1.38,R*.13,Body);
        if(Floor.bBlockingHit&&Floor.ImpactNormal.Z>.66) {
            const double Height=Pos().Z-Floor.ImpactPoint.Z;
            const double Contact=1.-FMath::SmoothStep(1.05,1.36,Height/R);
            if(Contact>0.) {
                const FTransform& Frame=Hide->GetComponentTransform();
                const V N=Floor.ImpactNormal;
                const V LocalN=Frame.InverseTransformVectorNoScale(N)*Frame.GetScale3D();
                const double Zero=(Frame.GetTranslation()-Floor.ImpactPoint)|N;
                double Min=DBL_MAX;
                for(auto& Pt:Pose) Min=FMath::Min(Min,(Pt|LocalN)+Zero);
                const double Press=FMath::Clamp(Min+R*.035,-R*.22,R*.51)*Contact;
                const V Inward=Frame.InverseTransformVector(N);
                for(auto& Pt:Pose) {
                    const double Gap=(Pt|LocalN)+Zero;
                    const double Bias=1.-.43*FMath::SmoothStep(.0,1.3,Gap/R);
                    const double Z=Gap-Press*Bias;
                    Pt+=Inward*(FMath::Max(0.,-Z)*Contact-Press*Bias);
                }
            }
        }
    }
    if(UsesPads()&&!Curl) {
        // Carry the toes with the ankle through swing as well as stance.
        // Keep the small surface waves, but do not stretch the entire foot
        // with the ventral fold on a sudden transfer of body weight.
        for(const auto& Bind:D.AnkleBind) {
            const int i=Bind.Vertex,Leg=Bind.Leg;
            if(Severed&(1<<Leg)) continue;
            const V Joint=Pads[Leg].Joint.TransformPositionNoScale(Rest[i]);
            const V Change=Pose[i]-Joint;
            Pose[i]=FMath::Lerp(Pose[i],Joint+Change.GetClampedToMaxSize(.019)*.32,Bind.Carry);
        }
        for(int k=0;k<4;k++) if(!(Severed&(1<<k))) BendCalf(D,Pose,k,[](int,V Target){return Target;});
    }
    // The nearest folds enter the throat first. Draw the finished
    // ankle and calf together before fitting contacts. Carrying the
    // toes back to their joints afterwards strands the foot.
    const FVector4 IntakePose(Enveloped>0.f?SkinFrame.InverseTransformPosition(DrawTo):V::ZeroVector,Enveloped);
    auto InThroat=[](V Point,const FVector4& PullPose) {
        if(PullPose.W<=0.) return Point;
        const V Into(PullPose.X,PullPose.Y,PullPose.Z);
        const double Gap=FMath::Clamp(V::Dist(Point,Into)/3.7,0.,1.);
        const double Draw=FMath::SmoothStep(Gap*.41,.75+.25*Gap,PullPose.W);
        return FMath::Lerp(Point,Into,Draw);
    };
    if(Enveloped>0.f) for(V& Point:Pose) Point=InThroat(Point,IntakePose);
    // Capture reach before either last frame's print or this frame's
    // load can draw a corner away from its moving joint.
    TArray<V> FreeSurface=Pose;
    // Resolve the moving sole before fitting the skin to the crowd.
    // If a runner loses balance, the shin can roll over the new bones
    // instead of folding around a full-height capsule for one frame.
    if(UsesPads()&&PriorFrame&&Dt>0.&&SkinStep!=INDEX_NONE&&SkinStep+1==Street.Frame) {
        const auto* Last=Hide->GetProcMeshSection(0);
        if(Last&&Last->ProcVertexBuffer.Num()==Pose.Num()&&Last->SectionLocalBox.IsValid) {
            const FBox Path=Last->SectionLocalBox.TransformBy(*PriorFrame)+
                FBox(FreeSurface.GetData(),FreeSurface.Num()).TransformBy(SkinFrame);
            Street.StepOnCrowd(*this,D,*PriorFrame,*Last,Path,Dt);
        }
    }
    FLoadedSkin SkinBed;
    TArray<FBodyInstance*,TInlineAllocator<12>> FoldSupports;
    // Each convex hull supplies a separating plane through its nearest
    // point. All vertices on its near side imply the same for the faces
    // between them, including the thin edges that radial samples missed.
    // Work in the skin's uniform frame. The soft margin remains monotone
    // so the ridges do not turn inside out under a pile.
    {
        const auto& Frame=Hide->GetComponentTransform();
        const double Scale=FMath::Max(.01,Frame.GetScale3D().X);
        const V Root=Pos(),Center=Frame.InverseTransformPosition(Root);
        TArray<FOverlapResult> Surfaces;
        FCollisionQueryParams Query;
        Query.AddIgnoredComponent(Body);
        TArray<FBearingPatch,TInlineAllocator<12>> Patches;
        TArray<FSphere,TInlineAllocator<2>> Cores;
        struct FBarrier {V Axis;double Limit,Margin;int Patch=INDEX_NONE,Order=INDEX_NONE,HeelBounds=INDEX_NONE;double Crown=0.,Rim=0.;};
        struct FHeelEdge {
            FBox Bounds;
            FQuat ToMember;
            double Reach,Far;
            const FStreet::FReceiverPose* Carrier;
            bool Known;
            double Weight(V Ray) const {
                const double Room=Bounds.ComputeSquaredDistanceToPoint(ToMember.RotateVector(Ray));
                if(Room>=FMath::Square(Reach)) return 0.;
                return 1.-FMath::SmoothStep(FMath::Min(.078,Reach*.5),Reach,FMath::Sqrt(Room));
            }
        };
        TArray<FHeelEdge,TInlineAllocator<8>> HeelEdges;
        auto BearingAt=[&](const FBarrier& Plane,V Ray,double H) {
            if(Plane.HeelBounds>=0) return HeelEdges[Plane.HeelBounds].Weight(Ray);
            return Plane.Patch<0?1.:Patches[Plane.Patch].Weight(Ray,H);
        };
        TArray<FBarrier,TInlineAllocator<12>> Planes;
        // A foot and the core can be on opposite sides of a ledge.
        // Separate the extremity from each convex shape about its own
        // contact, then blend the two solutions through the calf.
        struct FToe {
            V Target,Local;
            bool Seated=false,Embedded=false;
            double PrintRadius2=0.;
            int BearingFan=INDEX_NONE;
            double Press=0.;
            V Palm=V::ZeroVector,Out=V::ZeroVector;
            V Peel=V::ZeroVector,Shear=V::ZeroVector;
            V PatchOrigin=V::ZeroVector,SeatShift=V::ZeroVector;
            TArray<FBarrier,TInlineAllocator<5>> Edges;
            // Each pair bounds one convex piece from the pad side and
            // the chest side. The two planes meet at an outside corner.
            struct FCorner {V Pad,Chest;double SoleLimit,ChestLimit;int HeelBounds;};
            TArray<FCorner,TInlineAllocator<5>> Corners;
        };
        FToe Toes[4];
        // A clean ankle sweep around one lip does not clear a second
        // convex part of the same body. Keep only the step-local ordinal
        // between the pressure fit and the fold passes.
        struct FClearHook {FBodyInstance* Body; int Member; int Leg;};
        TArray<FClearHook,TInlineAllocator<4>> ClearHooks;
        auto MountedHull=[](const FPart* Receiver) {
            // The same fixed support can change from a column to a pier
            // when the floor breaks. Its finite ends do not change.
            return Receiver&&(Receiver->Kind==FPart::Prop||Receiver->LoadBearing());
        };
        struct FShaft {V A,B;FBox Box;double Radius;int Wire=INDEX_NONE;bool PadSide=false;};
        TArray<FShaft,TInlineAllocator<24>> Shafts;
        const bool Spreading=this==&Street.Player&&UsesPads()&&Street.Web.Opening>0.&&FStreet::FWeb::SkinSail;
        TArray<FSteelContact,TInlineAllocator<8>> SailRails;
        auto SupportSheet=[&](V A,V B,double Gauge) {
            const V Seat=FMath::ClosestPointOnSegment(Center,A,B);
            const double Reach=Radius()/Scale;
            if(FMath::Min(V::DistSquared(Seat,A),V::DistSquared(Seat,B))<FMath::Square(Reach)) return;
            const V Out=(Center-Seat).GetSafeNormal();
            SailRails.Add(FSteelContact{A,B,Seat,Out,Gauge+.65/Scale,.012,Reach*.86});
        };
        auto RecordShaft=[&](V A,V B,double Radius,bool PadSide=false) {
            Shafts.Add({A,B,FBox(A.ComponentMin(B),A.ComponentMax(B)).ExpandBy(Radius),Radius,INDEX_NONE,PadSide});
            if(Spreading) SupportSheet(A,B,Radius);
        };
        const bool Mobile=UsesPads()&&!Curl;
        const bool Crushed=Squeeze>0.||Trapped;
        constexpr double SoleRelief=1.42,TreadGap=3.1;
        if(Mobile) for(int k=0;k<4;k++) if(!(Severed&(1<<k))) {
            auto& Toe=Toes[k];
            const auto& Joint=Pads[k].Joint;
            Toe.Local=Joint.TransformPositionNoScale(D.Pads[k]+Up*(.115-D.Pads[k].Z));
            Toe.Target=Frame.TransformPosition(Toe.Local);
            const auto& Paw=Street.Strand.Paws[k];
            Toe.Seated=Pads[k].Support.IsValid()||(this==&Street.Player&&Paw.Seated&&Paw.Base.IsValid());
            if(this==&Street.Player&&Paw.Seated&&Paw.Base.IsValid()) {
                Toe.Press=FMath::Min(1.3,Paw.Strain);
                Toe.Palm=Frame.InverseTransformPosition(Paw.Point);
                Toe.Out=Frame.InverseTransformVectorNoScale(Paw.Normal);
                // The ankle is centred between the digits. Choose a
                // physical pad in the rest scan once per stance pose.
                // Its identity stays fixed as the knee turns and the
                // skin spreads under load.
                const V SoleCentre=D.Pads[k]-Up*D.Pads[k].Z;
                int Tip=INDEX_NONE;
                double Best=DBL_MAX;
                for(int j:D.Soles[k]) {
                    const V Offset=D.P[j]-SoleCentre;
                    const double Score=Offset.SizeSquared()+2.*Offset.Z*Offset.Z;
                    if(Score<Best) {Best=Score;Tip=j;}
                }
                if(Tip!=INDEX_NONE) {
                    Toe.PatchOrigin=D.P[Tip];
                    Toe.SeatShift=(Toe.Palm+Toe.Out*(.31/Scale)-Pose[Tip]).GetClampedToMaxSize(.18);
                }
                const V Reaction=Frame.InverseTransformVectorNoScale(Paw.Reaction);
                Toe.Shear=V::VectorPlaneProject(Reaction,Toe.Out).GetClampedToMaxSize(1.);
            } else if(Toe.Seated) {
                // The ankle describes a plane. Each sculpt has a
                // different thickness under it. Let the lowest part of
                // the flesh settle onto that plane before fitting the
                // pad to the actual curbs and obstacles. Keep shallow
                // relief and never reach across a missing tread.
                const V Down=-Joint.GetRotation().RotateVector(Up);
                const V SoleCentre=Toe.Local+Down*.115;
                double Gap=DBL_MAX;
                for(int j:D.Soles[k]) {
                    Gap=FMath::Min(Gap,(SoleCentre-Pose[j])|Down);
                    if(Crushed) Toe.PrintRadius2=FMath::Max(Toe.PrintRadius2,V::DistSquared(Toe.Local,Pose[j]));
                }
                if(Crushed) for(const auto& Seat:Plants)
                    if(Seat.Index==6+k&&D.Fan.IsValidIndex(Seat.TreadDigit)) Toe.BearingFan=D.Fan[Seat.TreadDigit].X;
                Toe.PatchOrigin=D.Pads[k]-Up*D.Pads[k].Z;
                Toe.SeatShift=Down*FMath::Clamp(Gap-SoleRelief/Scale,.0,.029);
            } else if(this==&Street.Player) {
                // A few fibres stay on the last verified receiver as
                // the pad rolls off. New supports always take priority.
                V Contact,Face;
                if(Paw.Adhesion(Contact,Face)) {
                    const V Patch=D.Pads[k]-Up*D.Pads[k].Z;
                    const V Here=Joint.TransformPositionNoScale(Patch);
                    const V Touch=Frame.InverseTransformPosition(Contact);
                    const V Gap=Touch-Here;
                    const V N=Frame.InverseTransformVectorNoScale(Face);
                    if((Gap|N)<.0&&Gap.SizeSquared()<.57*.57) {
                        Toe.Out=N;
                        Toe.Palm=Touch;
                        Toe.PatchOrigin=Patch;
                        const double Stretch=1.-FMath::SmoothStep(.25,.57,Gap.Size());
                        Toe.Peel=Gap*(Stretch*FMath::SmoothStep(.03,.25,Paw.Strain));
                    }
                }
            }
            if(Toe.Seated)
                Toe.Edges.Add({-Joint.GetRotation().RotateVector(Up),.115-.23/Scale,FMath::Min(.008,1.52/Scale)});
        }
        // At fixed mass the linear reach needed to replace a lost
        // volume scales with the cube root of the compression ratio.
        // Query the wider recess before allowing any material into it.
        const double Horizon=1.62*FMath::Pow(1.-FMath::Clamp(LostVolume,.0,.35),-1./3.);
        // Survey the highest loaded ridge as well as the neutral
        // shell. Keep the original overlap padding around both.
        const double ShoulderLoad=FMath::SmoothStep(.04,.54,double(Squeeze));
        const double Survey=Horizon+(Mobile&&!Enveloped?
            ShoulderLoad*FRefillThickness::RecessLimit*FRefillThickness::Layer(1.):0.);
        const double BroadRadius=(Survey+.07)*Scale;
        // A foreleg can reach past the pressure field of the chest.
        // Include its entire contact region in the scene query. Keep
        // the original limits on each local pressure solve.
        double ContactRadius=BroadRadius;
        // A turned six-legged mantle can project well beyond the
        // volume recovery horizon. Include the actual posed skin so
        // the member planes and steel fold pass see the same rails.
        if(!UsesPads()) {
            double ReachSq=0.;
            for(const V& Point:Pose) ReachSq=FMath::Max(ReachSq,V::DistSquared(Center,Point));
            ContactRadius=FMath::Max(ContactRadius,FMath::Sqrt(ReachSq)*Scale);
        }
        if(Mobile) for(int k=0;k<4;k++) if(!(Severed&(1<<k)))
            ContactRadius=FMath::Max(ContactRadius,V::Dist(Toes[k].Target,Root)+.82*Scale);
        if(Street.World->OverlapMultiByChannel(Surfaces,Root,FQuat::Identity,ECC_Visibility,
            FCollisionShape::MakeSphere(ContactRadius),Query)) {
            for(const auto& Hit:Surfaces) {
                auto* Object=Hit.GetComponent();
                if(!Object||!Hit.bBlockingHit||!Object->IsPhysicsCollisionEnabled()) continue;
                auto* Part=Street.Parts.Find(Object);
                if(Part&&(Part->Kind==FPart::Prey||Part->Kind==FPart::Bird)) continue;
                // The foot drives a loose meal aside. Until it has moved,
                // fit the whole pad to its current hull. Leaving that to
                // the final sweep can trap a single corner on the far side.
                const bool Meal=Part&&Part->Kind==FPart::Meat&&!Part->DetachedLeg();
                if(Object==Street.Player.Body||Object==Street.Rival.Body||Object==Street.Scout.Body) {
                    if(Mobile&&Squeeze>0.f&&!Enveloped) {
                        const auto* Ball=CastChecked<USphereComponent>(Object);
                        Cores.Emplace(Frame.InverseTransformPosition(Ball->GetComponentLocation())-Center,
                            (Ball->GetScaledSphereRadius()+.65)/Scale);
                    }
                    continue;
                }
                V Point;
                // Instanced pavement has no single body. Query the actual
                // tile that overlapped the skin, including broken curbs.
                auto* Rigid=Object->GetBodyInstance(NAME_None,true,Hit.GetItemIndex());
                if(!Rigid) continue;
                // Fixed pavement and a brick lying on it can present
                // the same normal. Keep both surfaces for the final fit.
                if(Mobile&&!Meal) {
                    if(Rigid->IsInstanceSimulatingPhysics()) SkinBed.Loose.AddUnique(Rigid);
                    else SkinBed.Backing.AddUnique(Rigid);
                }
                // A pad can touch a tread and run into the riser of the
                // very same object. Test the actual members, not just
                // the one nearest to the ankle. Preserve the support
                // face on the other side of a corner from the chest.
                // The same thin cylinder can be carried by a batch
                // or fall as a loose body. Derive its segment from the
                // cooked shape in the actual frame of that instance.
                // Include the torso even while the limbs are tucked.
                const auto* ShapeMesh=Cast<Mesh>(Object);
                const UStaticMesh* Model=ShapeMesh?ShapeMesh->GetStaticMesh():nullptr;
                const bool Tube=Model&&(Model->GetFName()==TEXT("Cylinder")||
                    Model->GetFName()==TEXT("StreetCylinder"));
                // The broad contact plane of a moving ladder misses the
                // space between its rungs. Each narrow member can catch
                // a fold across the trunk even with every paw retracted.
                // A stationary rung under a planted foot uses the actual
                // convex contact below. A loose section cannot support
                // the foot and can hit the rest of the skin in flight.
                const bool Ironwork=Part&&Part->FireEscape()&&(!Mobile||Object->IsSimulatingPhysics());
                const bool FixedRail=Spreading&&!Tube&&!Ironwork&&!Rigid->IsInstanceSimulatingPhysics();
                int FitMember=INDEX_NONE;
                if(Mobile||Tube||Ironwork||FixedRail) VisitContactHulls(*Rigid,[&](const auto& Hull,const FTransform& BodyFrame,const FBox& Box) {
                    ++FitMember;
                    if(Tube||Ironwork||FixedRail) {
                        const V Half=Box.GetExtent();
                        const int Long=Tube||Half.Z>=FMath::Max(Half.X,Half.Y)?2:Half.X>Half.Y?0:1;
                        V CrossSection=Half;
                        CrossSection[Long]=0.;
                        const double Gauge=Tube?CrossSection.GetMax():CrossSection.Size();
                        if(Gauge<=.11*Scale&&Half[Long]>4.*Gauge) {
                            const V Mid=BodyFrame.TransformPosition(Box.GetCenter());
                            const V End=BodyFrame.TransformVectorNoScale(Half-CrossSection);
                            const auto* Track=Tube?Street.RigidReceivers.Find(Object):nullptr;
                            const V RailA=Frame.InverseTransformPosition(Mid-End),RailB=Frame.InverseTransformPosition(Mid+End);
                            if(Tube||Ironwork) RecordShaft(RailA,RailB,Gauge/Scale,
                                Tube&&(!Track||Track->Cable||(Part&&Part->RoundShaft())));
                            // A taut sheet can drape across a rectangular
                            // rail just as it can across a pipe. Use the
                            // enclosing gauge only for that first fold.
                            // The solid corners retain their exact sweeps.
                            else {
                                // Only brace a sheet whose span from the
                                // chest meets the finite rail. A flyby
                                // above it leaves both banks free.
                                const FBox RailBounds=Box.ExpandBy(.65);
                                const V Hub=BodyFrame.InverseTransformPosition(Root);
                                for(const V& Rib:Street.Web.Point) {
                                    const V Ray=BodyFrame.InverseTransformVectorNoScale(Rib);
                                    if(!FMath::LineBoxIntersection(RailBounds,Hub,Hub+Ray,Ray)) continue;
                                    SupportSheet(RailA,RailB,Gauge/Scale);
                                    break;
                                }
                            }
                        }
                    }
                    if(!Mobile) return;
                    // A loaded heel can be behind a lip while the
                    // upper calf is still crossing its outside edge.
                    // Include the full folded shin in the broad phase.
                    const double Reach=.90*Scale;
                    Chaos::FVec3 ChestNormal;
                    const double Distance=Hull.PhiWithNormal(BodyFrame.InverseTransformPositionNoScale(Root),ChestNormal);
                    const V ChestAxis=Frame.InverseTransformVectorNoScale(-BodyFrame.TransformVectorNoScale(ChestNormal));
                    // A wire can catch a knee with the heel still well
                    // clear. Include thin sections in the chest sweep.
                    if(Box.GetSize().GetMin()<.34*Scale&&Distance<BroadRadius)
                        FoldSupports.AddUnique(Rigid);
                    for(int k=0;k<4;k++) {
                        if(Severed&(1<<k)) continue;
                        auto& Toe=Toes[k];
                        const V Probe=BodyFrame.InverseTransformPositionNoScale(Toe.Target);
                        if(Box.ComputeSquaredDistanceToPoint(Probe)>Reach*Reach) continue;
                        Chaos::FVec3 Out;
                        double Gap=Hull.PhiWithNormal(Probe,Out);
                        if(Gap>Reach) continue;
                        const bool SeparatePad=(Out|ChestNormal)<.99999;
                        if(SeparatePad) FoldSupports.AddUnique(Rigid);
                        if(Gap>.82*Scale) continue;
                        if(Gap<.012*Scale+.31) {
                            // There is no positive contact radius about
                            // this ankle. Use the core's incoming side
                            // instead of allowing an inverted pad.
                            Toe.Embedded=true;
                            Toe.Seated=false;
                            continue;
                        }
                        // The ankle can be behind a rim while the outer toe
                        // stands on top. Its diagonal tangent would peel the
                        // toe off the deck. Verify the print against this
                        // convex member and keep both joints above its face.
                        if(SeparatePad&&Toe.Seated&&!Crushed&&Part&&Part->Kind==FPart::Loose&&Pads[k].Support.Get()==Object)
                            for(const auto& Leg:Plants) if(Leg.Index==6+k&&Leg.Floor.Get()==Object&&
                                                         Leg.Instance==Hit.GetItemIndex()&&Leg.Normal.Z>=.54) {
                                const V Site=BodyFrame.InverseTransformPositionNoScale(Leg.Point);
                                if(((Probe-Site)|Out)<=Gap||!Box.ExpandBy(.01).IsInside(Site)) break;
                                const V Face=BodyFrame.InverseTransformVectorNoScale(Leg.Normal);
                                const V Above=Site+Face*.31;
                                Chaos::FVec3 Paid;
                                const double Rise=Hull.PhiWithNormal(Above,Paid);
                                if(!Paid.Equals(Face,.001)||!(Above-Paid*Rise).Equals(Site,.01)) break;
                                const double Height=Rise+((Probe-Above)|Paid);
                                if(Height<=.012*Scale+.31||
                                   Rise+((BodyFrame.InverseTransformPositionNoScale(Root)-Above)|Paid)<0.) break;
                                Out=Paid;
                                Gap=Height;
                                break;
                            }
                        const V Direction=Frame.InverseTransformVectorNoScale(-BodyFrame.TransformVectorNoScale(Out));
                        // Keep a free paw on the approach side of a pane
                        // that divides the limb. A short piece can cross
                        // the chord to the chest behind a bent leg without
                        // reaching a single face. Leave that paw on its
                        // local pressure fit and retain the motion sweeps.
                        if(!Toe.Seated&&Distance>.31&&(Direction|ChestAxis)<-.39) {
                            const double Fraction=Gap/(Gap+Distance);
                            const V Between=FMath::Lerp(Probe,BodyFrame.InverseTransformPositionNoScale(Root),Fraction);
                            Chaos::FVec3 InsideNormal;
                            if(Hull.PhiWithNormal(Between,InsideNormal)<0.) {
                                if(Toe.Embedded) continue;
                                const auto& Limb=D.LimbFaces[k];
                                const int VisibleEnd=Tendon->IsVisible()?D.Extended.Num():D.Index.Num();
                                const FBox ContactBox=Box.ExpandBy(.31);
                                const auto ToCut=Frame.GetRelativeTransform(BodyFrame);
                                const FBox Around=ContactBox.TransformBy(ToCut.Inverse());
                                Toe.Embedded=Limb.IsEmpty();
                                for(int j=0;j<Limb.Num()&&!Toe.Embedded;j+=FScan::FoldBatch) {
                                    FBox Band(ForceInit);
                                    D.FoldCorners(k,j,VisibleEnd,0,[&](int Id,bool){Band+=Pose[Id];});
                                    if(!Band.IsValid||!Band.Intersect(Around)) continue;
                                    const int Stop=FMath::Min(j+FScan::FoldBatch,Limb.Num());
                                    for(int m=j;m<Stop&&Limb[m]<VisibleEnd;++m) {
                                        FBox FaceBox(ForceInit);
                                        for(int t=0;t<3;++t) FaceBox+=ToCut.TransformPosition(Pose[D.Index[Limb[m]+t]]);
                                        if(ContactBox.Intersect(FaceBox)) {Toe.Embedded=true;break;}
                                    }
                                }
                                // The leg can already curl around a corner.
                                // A hit on the shin does not move the ankle through
                                // the member. Keep its pressure fit only when one
                                // plane clears the joint over the whole curved path.
                                if(Toe.Embedded&&!Limb.IsEmpty()&&Part&&
                                   PriorFrame&&PriorJoints.IsValidIndex(k)&&SkinStep!=INDEX_NONE&&SkinStep+1==Street.Frame) {
                                    const auto* HookCarrier=Street.RigidReceivers.Find(Object);
                                    const bool Travelling=Part->Kind==FPart::Loose&&HookCarrier&&
                                        HookCarrier->Continuous&&HookCarrier->Step==Street.Frame;
                                    const bool FixedHook=MountedHull(Part)&&
                                        !HookCarrier&&!Rigid->IsInstanceSimulatingPhysics();
                                    if(Travelling||FixedHook) {
                                        const V HookBase=D.Pads[k]+Up*(.115-D.Pads[k].Z);
                                        const V HookOldWorld=PriorFrame->TransformPosition(PriorJoints[k].TransformPositionNoScale(HookBase));
                                        FLimbMotion HookTrack(Travelling?HookCarrier->Start:BodyFrame,BodyFrame);
                                        // Chaos rotations can arrive with float roundoff.
                                        // Separate the shortest rigid arc from any scale.
                                        HookTrack.Start.NormalizeRotation();
                                        HookTrack.End.NormalizeRotation();
                                        const V HookFrom[]={HookTrack.Start.InverseTransformPositionNoScale(HookOldWorld)},HookTo[]={Probe};
                                        const double HookSide=Gap+FMath::Min(.0,(HookFrom[0]-Probe)|Out);
                                        FBox HookEnvelope(ForceInit);
                                        double HookExtentSq=0.;
                                        double Deviation=.125*HookTrack.ChordBend(HookFrom,HookTo,HookEnvelope,HookExtentSq);
                                        // A straight world stroke bends only transverse to
                                        // a rigid turn's axis. Only the normal component can
                                        // close the supporting gap. Keep the full allowance
                                        // when the receiver also changes scale.
                                        const FLimbMotion::FChordTurn Turn(HookTrack);
                                        if(Turn.Rigid&&Turn.S>0.) {
                                            const V Axis=HookTrack.Start.InverseTransformVectorNoScale(Turn.Axis/Turn.S);
                                            Deviation*=FMath::Min(1.,(Axis^Out).Size()+1.e-10);
                                        }
                                        // On a rolling face a single chord can spend more
                                        // clearance than the whole gap. Bisect only an
                                        // uncertain arc. Halving the time step quarters
                                        // the same acceleration bound. A sampled contact
                                        // or any unresolved interval keeps the ankle held.
                                        const double Margin=.012*Scale+.31;
                                        double Room=HookSide;
                                        if(Turn.Rigid) for(int Steps=2;Steps<=16&&Room>Margin&&Room-Deviation<=Margin;Steps*=2) {
                                            for(int h=1;h<Steps&&Room>Margin;h+=2) {
                                                const double T=double(h)/Steps;
                                                const V Sample=HookTrack.At(T).InverseTransformPositionNoScale(
                                                    FMath::Lerp(HookOldWorld,Toe.Target,T));
                                                Room=FMath::Min(Room,Gap+((Sample-Probe)|Out));
                                            }
                                            Deviation*=.25;
                                        }
                                        if(Room-Deviation>Margin) {
                                            Toe.Embedded=false;
                                            ClearHooks.Add({Rigid,FitMember,k});
                                        }
                                    }
                                }
                                if(Toe.Embedded) continue;
                            }
                        }
                        // The ankle and the blended shin bear on the same
                        // finite member. The planes can meet well above its
                        // top. Keep full pressure across its cooked footprint
                        // and limit the spread to the loaded half-thickness.
                        int EdgeIndex=INDEX_NONE;
                        // A carried print can still be beyond a mounted lip
                        // when the ankle takes a tread. Both free recovery
                        // and the seated stroke need that same finite bound.
                        if(Part&&SeparatePad&&(Part->Kind==FPart::Loose||
                           (Crushed&&!Toe.Embedded&&Dt>0.&&PriorFrame&&
                            SkinStep!=INDEX_NONE&&SkinStep+1==Street.Frame&&MountedHull(Part)&&
                            !Rigid->IsInstanceSimulatingPhysics()&&!Street.RigidReceivers.Contains(Object)))) {
                            const double Lip=FMath::Min(FBearingPatch::Lip,(Box.GetExtent()|Out.GetAbs())/Scale);
                            const FQuat ToMember=BodyFrame.GetRotation().Inverse()*Frame.GetRotation();
                            // A clipped corner can leave two neighbouring digits
                            // behind the brick, but only one behind its box.
                            // Cache the true back support while the hull is locked.
                            double Far=((Probe-Box.GetCenter())|Out)+(Box.GetExtent()|Out.GetAbs());
                            if(Crushed&&!Toe.Seated&&!Toe.Embedded&&Out.GetAbsMax()<.99999) {
                                Chaos::FVec3 Stretch;
                                Chaos::FReal Margin;
                                const auto* Shape=Chaos::UnwrapImplicit<Chaos::FConvex>(Hull,Stretch,Margin);
                                if(Shape&&Stretch.GetAbsMin()>UE_SMALL_NUMBER) {
                                    int32 Vertex=INDEX_NONE;
                                    const V Back=Shape->SupportScaled(-Out,Margin,Stretch,Vertex);
                                    if(Vertex!=INDEX_NONE) Far=FMath::Min(Far,(Probe-Back)|Out);
                                }
                            }
                            const auto* Carrier=Crushed&&Part->Kind==FPart::Loose?
                                Street.RigidReceivers.Find(Object):nullptr;
                            const bool Known=Carrier?Carrier->Continuous&&Carrier->Step==Street.Frame&&
                                Carrier->End.Equals(BodyFrame,1.e-5):Part->Kind!=FPart::Loose;
                            EdgeIndex=HeelEdges.Add({FBox((Box.Min-Probe)/Scale,(Box.Max-Probe)/Scale),ToMember,Lip,Far/Scale,
                                Carrier,Known});
                        }
                        // A released print can lag a tucked ankle by a
                        // full stride. Use the whole shin contact range
                        // for that print, measured from the ankle. A ray
                        // from the chest can cut behind a bent leg.
                        if(Gap<=.58*Scale||(Crushed&&!Toe.Seated)) {
                            // The soft contact band must stay within
                            // the travel of the skin on a hard surface.
                            // The same relief applies when a moving face
                            // reaches the pad before it has taken weight.
                            const double Margin=FMath::Min(.009,1.67/Scale);
                            Toe.Edges.Add({Direction,(Gap-.31)/Scale,Margin,INDEX_NONE,INDEX_NONE,EdgeIndex});
                        }
                        if(Distance>.31)
                            Toe.Corners.Add({Direction,ChestAxis,(Gap-.31)/Scale,(Distance-.31)/Scale,EdgeIndex});
                    }
                });
                // The cheek can overtake a cut as the meal shrinks.
                // Fit it to the same finite convex hull as the feet.
                // After release only the retracting lips can still
                // press it. A loose piece under a foot must yield.
                if(Meal&&Grip.Get()!=Object) {
                    if(Grip.IsValid()||ReachTime<=0.f||D.Rims.IsEmpty()||D.Rims[0].IsEmpty()) continue;
                    if(V::DistSquared(Socket(D.Rims[0]),Object->GetComponentLocation())>Part->Size.SizeSquared()) continue;
                }
                auto Bear=[&](const FPart* Stone,V AnchorPoint,V SurfacePoint,double Gap,
                              const FKConvexElem* Member=nullptr,const FKBoxElem* Panel=nullptr) {
                    // A reaching foot can be beyond the mantle radius.
                    // It must still be able to use the incoming side of
                    // the solid if its own pivot has become embedded.
                    if(Gap<=0||Gap>ContactRadius) return;
                    const V WorldAxis=(SurfacePoint-Root).GetSafeNormal();
                    const V Axis=Frame.InverseTransformVectorNoScale(WorldAxis);
                    const bool Moving=Object->IsSimulatingPhysics();
                    const V SurfaceVelocity=Moving?Object->GetPhysicsLinearVelocityAtPoint(SurfacePoint):V::ZeroVector;
                    const double Closing=(LastSpeed-SurfaceVelocity)|WorldAxis;
                    auto LeadFor=[&](double Rate){return FMath::Clamp(Rate*Dt*.41,0.,.11*Scale);};
                    const double Lead=LeadFor(Closing);
                    const bool Under=(Root.Z-SurfacePoint.Z)>Gap*.765;
                    // A round trunk rolls against the fitted flank on the
                    // same cooked surface as a tread. There is no projecting
                    // rubble edge. Only anticipate travel up to core contact.
                    const bool RollingStock=Tube&&Moving&&!Member&&Stone&&Stone->Kind==FPart::Loose&&Stone->TimberStock();
                    // At rest a wide unbroken slab can bear directly on the
                    // crown. Keep the extra clearance near its rim and when
                    // approaching at speed, where the edge can catch a fold.
                    const double Compression=FMath::SmoothStep(.13,.74,double(Squeeze));
                    double Bearing=0.;
                    const double Overhead=(SurfacePoint.Z-Root.Z)/Gap;
                    if(Overhead>.765&&!RollingStock&&!Member&&!Panel&&Stone&&Stone->Kind==FPart::Loose&&
                       Compression>0.) {
                        const V Half=Stone->Size*.5;
                        const auto FaceRotation=Object->GetComponentQuat();
                        const V Site=FaceRotation.UnrotateVector(SurfacePoint-AnchorPoint);
                        const V FacingAxis=FaceRotation.UnrotateVector(WorldAxis);
                        if(FBearingPatch::Covers(FBox(-Half,Half),Site,FacingAxis,Scale,Stone->Outline)) {
                            // A roof pivoting about the site can still close on the
                            // crown. Maximise normal speed over the covered disk
                            // before clamping. The centre keeps its own lead.
                            const double Tilt=Moving&&Lead<.11*Scale?
                                Scale*(Object->GetPhysicsAngularVelocityInRadians()^WorldAxis).Size():0.;
                            double Strain=0.;
                            if(Tissue.Awake) for(const V& Shift:Tissue.Offsets)
                                Strain=FMath::Max(Strain,Shift.SizeSquared());
                            Bearing=Compression*FMath::SmoothStep(.765,.96,Overhead)*
                                (1.-FMath::SmoothStep(.0,.11*Scale,LeadFor(Closing+Tilt)))*
                                (1.-FMath::SmoothStep(.0,Cell*Cell,Strain));
                        }
                    }
                    const double Reserve=Stone&&Stone->Kind==FPart::Loose?FMath::Min(4.6,Stone->Size.GetMin()*.16):.89;
                    const double Edge=(Under||RollingStock)?.24:Reserve;
                    const double TravelToCore=Under?0.:RollingStock?FMath::Min(Lead,FMath::Max(0.,Gap-Radius())):Lead;
                    const double Limit=FMath::Max(.07,(Gap-Edge-TravelToCore)/Scale);
                    if(Member||Panel||(Stone&&(Stone->Kind==FPart::Loose||Stone->Kind==FPart::FallingSpan||Stone->Kind==FPart::Timber))) {
                        V Span=Member?Member->ElemBox.GetSize():Stone->Size;
                        FQuat Turn=Object->GetComponentQuat();
                        if(Panel) {
                            // Match FKBoxElem's closest point query, including
                            // a scaled offset and the individual panel axes.
                            const auto& Mount=Object->GetComponentTransform();
                            const auto Scaled=Panel->GetFinalScaled(Mount.GetScale3D(),FTransform::Identity);
                            Span=V(Scaled.X,Scaled.Y,Scaled.Z);
                            Turn=(Panel->GetTransform()*Mount).GetRotation();
                        }
                        const V Middle=Frame.InverseTransformPosition(AnchorPoint)-Center;
                        const FQuat Orientation=Frame.GetRotation().Inverse()*Turn;
                        const int Patch=Patches.AddDefaulted();
                        FBearingPatch& Bounds=Patches[Patch];
                        Bounds.Depth=Gap/Scale;
                        // Align one edge with the long grain of the member.
                        V Longest=V::ZeroVector;
                        for(int i=0;i<3;i++) {
                            V EdgeAxis=V::ZeroVector;
                            EdgeAxis[i]=Span[i];
                            EdgeAxis=V::VectorPlaneProject(Orientation.RotateVector(EdgeAxis),Axis);
                            if(EdgeAxis.SizeSquared()>Longest.SizeSquared()) Longest=EdgeAxis;
                        }
                        Bounds.Across=Longest.GetSafeNormal();
                        Bounds.Along=Axis^Bounds.Across;
                        auto Project=[&](V Local) {
                            Bounds.Project(Middle+Orientation.RotateVector(Local)/Scale,Axis);
                        };
                        if(Member) {
                            // At a convex edge the reported distance and
                            // the returned normal can describe different
                            // features. Seat the plane on the foremost
                            // vertex of this member in that direction.
                            // Bites shrink the component. Project the same
                            // scaled member used by GetClosestPointAndNormal.
                            const V MemberScale=Object->GetComponentScale();
                            for(const V& Corner:Member->VertexData) {
                                const V Offset=MemberScale*Member->GetTransform().TransformPosition(Corner);
                                const V Relative=Middle+Orientation.RotateVector(Offset)/Scale;
                                Bounds.Project(Relative,Axis);
                                Bounds.Depth=FMath::Min(Bounds.Depth,FMath::Max(.0,Relative|Axis));
                            }
                        } else {
                            auto Include=[&](FVector2D Corner) {
                                for(double Side:{-.5,.5}) Project(Span*V(Side,Corner.X-.5,Corner.Y-.5));
                            };
                            if(Panel||Stone->Outline.IsEmpty()) {
                                Include({0.,0.});Include({0.,1.});Include({1.,0.});Include({1.,1.});
                            } else for(const auto& Corner:Stone->Outline) Include(Corner);
                        }
                        const double Stop=FMath::Max(.07,Limit-(Gap/Scale-Bounds.Depth));
                        const double Cushion=(Under||RollingStock)?.011:FRefillThickness::Layer(Compression);
                        Planes.Add({Axis,Stop,Cushion,Patch});
                        Planes.Last().Crown=Bearing;
                        if(Bearing>0.) Planes.Last().Rim=FMath::Max(.07,(Gap-.24-TravelToCore)/Scale);
                        return;
                    }
                    auto* Same=Planes.FindByPredicate([&](const FBarrier& Plane){return Plane.Patch<0&&(Plane.Axis|Axis)>.9999999;});
                    if(Same) Same->Limit=FMath::Min(Same->Limit,Limit);
                    else Planes.Add({Axis,Limit,Under?.011:.092});
                };
                // The closest point on a crushed door can jump to a
                // neighbouring panel. Fit both finite supports so the
                // flank can keep bearing on the original fold.
                const auto* Vehicle=Street.Coachwork.Find(Object);
                if(Vehicle||(Part&&(Meal||Part->DetachedLeg()||Part->FireEscape()||
                    Part->Furnished()||Part->FabricCanopy()||Part->FoldedCanvas()||
                    Part->Finish==TEXT("roofTank")||Part->Finish==TEXT("bark")||Part->Finish==TEXT("bough")))) {
                    // Branches, rails and folds of canvas have separate
                    // convex members. A single tangent to the nearest
                    // rib leaves the next one free to pierce the skin.
                    const auto* Setup=Object->GetBodySetup();
                    // A case uses native boxes for the back and each tray.
                    // Keep both lips of a slot even after it tears loose.
                    const bool Panels=Setup&&Part&&Part->Furnished()&&!Setup->AggGeom.BoxElems.IsEmpty();
                    if(Setup&&(Panels||!Setup->AggGeom.ConvexElems.IsEmpty())) {
                        VisitSkinBearings(*Setup,Object->GetComponentTransform(),Part,Vehicle,Root,Bear);
                        if(Panels) for(const auto& Box:Setup->AggGeom.BoxElems) {
                            const auto& Mount=Object->GetComponentTransform();
                            V NearPoint,Normal;
                            const double Gap=Box.GetClosestPointAndNormal(Root,Mount,NearPoint,Normal);
                            Bear(Part,Mount.TransformPosition(Box.Center),NearPoint,Gap,nullptr,&Box);
                        }
                        continue;
                    }
                }
                if(Meal) continue;
                if(Part&&Part->HasWindows()) {
                    FPart Current=*Part;
                    Current.Center=Object->GetComponentLocation();
                    Current.Angle=Object->GetComponentRotation();
                    const auto Solids=Current.WindowSolids();
                    if(!Solids.IsEmpty()) {
                        for(const auto& Stone:Solids) {
                            const V At=Stone.ClosestOnPrism(Root);
                            Bear(&Stone,Stone.Center,At,V::Distance(Root,At));
                        }
                        continue;
                    }
                }
                const double Distance=Rigid->GetDistanceToBody(Root,Point);
                Bear(Part,Object->GetComponentLocation(),Point,Distance);
            }
        }
        // Loose gravel normally gives way. Only pieces which failed
        // the swept exit test and reached living tissue can carry a
        // reaction into this step. Sample their current pose again.
        for(int Index:TrappedChips) if(Street.Chips.IsValidIndex(Index)) {
            const auto& Chip=Street.Chips[Index];
            const V At=Frame.InverseTransformPosition(Chip.P);
            const FQuat Angle=Frame.GetRotation().Inverse()*Chip.Turn;
            const V Half=Chip.Dimensions()*(.5/Scale)+V(.38/Scale);
            V Axis;
            FBearingPatch Main;
            if(Main.Block(At-Center,Angle,Half,Survey,Axis))
                Planes.Add({Axis,Main.Depth,.023,Patches.Add(Main)});
            for(auto& Toe:Toes) if(Toe.Seated) {
                FBearingPatch Patch;
                if(Patch.Block(At-Toe.Local,Angle,Half,.58,Axis))
                    Toe.Edges.Add({Axis,Patch.Depth,.012,Patches.Add(Patch)});
                else if(Patch.Depth<1.e-5) Toe.Seated=false;
            }
        }
        // Protruding hooks can reach the skin even when the concrete
        // is outside the overlap sphere. Test the final elastic shape
        // of the steel, and constrain only rays that cross the metal.
        const int BeforeSteel=Planes.Num();
        for(const auto& Row:Street.Reinforcement) {
            if(Row.Key->Bounds.GetBox().ComputeSquaredDistanceToPoint(Root)>ContactRadius*ContactRadius) continue;
            const FTransform LocalSteel=Row.Key->GetComponentTransform().GetRelativeTransform(Frame);
            for(const auto& Bar:Row.Value.Bars) {
                V A=LocalSteel.TransformPosition(Bar.At(0))-Center;
                for(int i=1;i<FExposedBar::Rings;i++) {
                    const V B=LocalSteel.TransformPosition(Bar.At(i))-Center;
                    FBearingPatch Contact;
                    V Direction;
                    // Exact triangle intersections do not depend on
                    // whether the rod casts a shadow from the nucleus.
                    // In particular a rod may divide the calf from a
                    // seated ankle without reaching the central muscle.
                    const FBox Segment=FBox(A.ComponentMin(B)+Center,A.ComponentMax(B)+Center)
                        .ExpandBy(FExposedBar::Radius/Scale);
                    if(Segment.ComputeSquaredDistanceToPoint(Center)<=FMath::Square(ContactRadius/Scale))
                        // The ankle and chest can straddle the exposed end,
                        // just as they can a broken mast. Seat each caught
                        // face on its own anatomical side of the steel.
                        RecordShaft(A+Center,B+Center,FExposedBar::Radius/Scale,true);
                    if(Contact.Shaft(A,B,(FExposedBar::Radius+.8)/Scale,Survey,Direction))
                        Planes.Add({Direction,Contact.Depth,.047,Patches.Add(Contact)});
                    if(Mobile) for(auto& Toe:Toes) if(Toe.Seated) {
                        const V Ankle=Toe.Local-Center;
                        const double Gauge=(FExposedBar::Radius+.8)/Scale;
                        const V Between=FMath::ClosestPointOnSegment(Ankle,A,B)-Ankle;
                        if(Between.SizeSquared()<=Gauge*Gauge) Toe.Seated=false;
                        else if(Contact.Shaft(A-Ankle,B-Ankle,Gauge,.58,Direction))
                            Toe.Edges.Add({Direction,Contact.Depth,.019,Patches.Add(Contact)});
                    }
                    A=B;
                }
            }
        }
        if(Street.Review&&Planes.Num()>BeforeSteel&&this==&Street.Player&&Street.Frame%4==0)
            UE_LOG(LogTemp,Display,TEXT("Steel patches %.2f segments %d"),Street.Time,Planes.Num()-BeforeSteel);
        // Combine contact pressures with a smooth upper bound. Even at
        // a corner the radius is below every individual barrier. Retain
        // compression in material coordinates as each stone rolls away.
        if(Indent.Num()!=Pose.Num()) {
            Indent.Init(0.f,Pose.Num());RecoveryRate.Init(0.f,Pose.Num());
        }
        // Displace a loaded fold sideways around the bearing surface.
        // Store shear in material coordinates. A moving slab cannot move
        // the imprint around instantly or release the whole body at once.
        ResidualPressure=Crushed?1.f:FMath::Max(0.f,ResidualPressure-Dt*1.72f);
        const bool Elastic=ResidualPressure>0.f;
        if(Elastic&&YieldOffset.Num()!=Pose.Num()) YieldOffset.Init(FVector3f::ZeroVector,Pose.Num());
        if(!Elastic) YieldOffset.Reset();
        const double Frequency=16.-10.7*ResidualPressure;
        const double Release=FMath::Exp(-Dt*Frequency);
        // The deepest folds unfold more slowly than a shallow dent.
        // As the pile releases the core, let the last shear settle.
        const double Pull=1.-FMath::Exp(-Dt*12.7);
        const double Free=1.-FMath::Exp(-Dt*(3.04+8.9*(1.-ResidualPressure)));
        // A merged bearing can move closer during collection. Finalize
        // its soft margin once after all coplanar limits are known.
        auto FinishLimits=[](auto& Barriers) {
            for(auto& Plane:Barriers)
                Plane.Margin=FMath::Min(Plane.Margin,.42*Plane.Limit);
        };
        // Pressed between several walls, the muscle needs room to roll
        // around the corner. Let a broad roof take the spare clearance
        // only while the free flanks can accept the displaced volume.
        for(auto& Face:Planes) if(Face.Crown>0.) {
            double Open=1.;
            for(const auto& Side:Planes) {
                if(FMath::Abs(Side.Axis|Face.Axis)>.6||Side.Limit>=1.2) continue;
                const double Reach=BearingAt(Side,Side.Axis*Side.Limit,Side.Limit);
                Open=FMath::Min(Open,1.-Reach*(1.-FMath::SmoothStep(.82,1.2,Side.Limit)));
            }
            Face.Crown*=Open;
            Face.Limit=FMath::Lerp(Face.Limit,Face.Rim,Face.Crown);
            Face.Margin=FMath::Lerp(Face.Margin,.02,Face.Crown);
        }
        FinishLimits(Planes);
        if(Mobile) for(auto& Toe:Toes) FinishLimits(Toe.Edges);
        // Index fixed rays by direction on a cube. The four corners of
        // a cell bound every linear half-space on it. A plane is omitted
        // only if all rays point away, or all miss even the broadest
        // possible soft lip. Preserve the order of the remaining planes.
        constexpr int Grid=3;
        using FPlanes=decltype(Planes);
        struct FSector {FPlanes All,Inner;};
        TArray<FSector> SectorsByFace;
        if(Planes.Num()>=12) {
            for(int i=0;i<Planes.Num();i++) Planes[i].Order=i;
            SectorsByFace.SetNum(6*Grid*Grid);
            for(int Face=0;Face<6;++Face) {
                const int Major=Face/2,U=(Major+1)%3,W=(Major+2)%3;
                for(int y=0;y<Grid;++y) for(int x=0;x<Grid;++x) {
                    V Ray=V::ZeroVector;
                    Ray[Major]=(Face&1)?-1.:1.;
                    Ray[U]=(2.*x+1.)/Grid-1.;
                    Ray[W]=(2.*y+1.)/Grid-1.;
                    auto Upper=[&](V Axis) {
                        return (Axis|Ray)+(FMath::Abs(Axis[U])+FMath::Abs(Axis[W]))/Grid;
                    };
                    auto Outside=[&](V Axis) {
                        return Upper(Axis)<-1.e-10*FMath::Max(1.,Axis.GetAbsMax());
                    };
                    auto& Bucket=SectorsByFace[(Face*Grid+y)*Grid+x];
                    for(const auto& Plane:Planes) {
                        if(Outside(Plane.Axis)) continue;
                        if(Plane.Patch>=0) {
                            const auto& Patch=Patches[Plane.Patch];
                            if(Patch.Misses(Plane.Axis,Outside)) continue;
                        }
                        Bucket.All.Add(Plane);
                        // For tips inside the unit cube, the largest
                        // projection on this plane is at a cell corner
                        // or the origin. A fit starts at the soft lip.
                        // A tangent slide starts later, at the face.
                        if(FMath::Max(0.,Upper(Plane.Axis))+1.e-10>=Plane.Limit-Plane.Margin)
                            Bucket.Inner.Add(Plane);
                    }
                }
            }
        }
        auto SectorAt=[&](V Ray)->const FSector* {
            if(SectorsByFace.IsEmpty()) return nullptr;
            const V A=Ray.GetAbs();
            const int Major=A.X>=A.Y&&A.X>=A.Z?0:A.Y>=A.Z?1:2;
            if(A[Major]<1.e-12) return nullptr;
            const int Face=2*Major+int(Ray[Major]<0.);
            const double ScaleToGrid=.5*Grid/A[Major];
            auto CellOf=[&](int k) {
                return FMath::Clamp(int(.5*Grid+Ray[k%3]*ScaleToGrid),0,Grid-1);
            };
            return &SectorsByFace[(Face*Grid+CellOf(Major+2))*Grid+CellOf(Major+1)];
        };
        auto Candidates=[&](V Ray)->const FPlanes& {
            // Pressure can act before a vertex reaches the soft lip.
            const auto* Sector=SectorAt(Ray);
            return Sector?Sector->All:Planes;
        };
        auto FitCandidates=[&](V Ray)->const FPlanes& {
            const auto* Sector=SectorAt(Ray);
            if(!Sector) return Planes;
            return Ray.GetAbsMax()<=1.?Sector->Inner:Sector->All;
        };
        // Use the same directional bounds for a proposed tangent slide.
        // When contact moves the tip across a sector boundary the list
        // changes. Resume at the next original plane, so that no bearing
        // can act twice or disappear just as it comes into reach.
        auto SlideAt=[&](V From,V& Move,const FBarrier& Plane) {
            const V End=From+Move;
            const double Height=End|Plane.Axis;
            if(Height<=Plane.Limit) return false;
            const double Into=Move|Plane.Axis;
            if(Into<=0.) return false;
            const double Amount=Plane.Patch>=0?
                Patches[Plane.Patch].StopSlide(From,End,Height,Into,Plane.Limit):
                FMath::Min(Into,Height-Plane.Limit)*BearingAt(Plane,End,Height);
            if(Amount==0.) return false;
            Move-=Plane.Axis*Amount;
            return true;
        };
        const bool AuditSlides=Street.Demolition&&Street.Review&&Street.Frame%48==0;
        auto SlideMantle=[&](V From,V Move) {
            const V Initial=Move;
            const auto& Bucket=FitCandidates(From+Move);
            for(const auto& Plane:Bucket) {
                if(!SlideAt(From,Move,Plane)||Plane.Order<0||&FitCandidates(From+Move)==&Bucket) continue;
                for(int k=Plane.Order+1;k<Planes.Num();k++) SlideAt(From,Move,Planes[k]);
                break;
            }
            if(AuditSlides) {
                V Reference=Initial;
                for(const auto& Plane:Planes) SlideAt(From,Reference,Plane);
                checkf(Reference.Equals(Move,1.e-10),TEXT("Sector search changed a tangent displacement"));
            }
            return Move;
        };
        auto FitAgainst=[&](V Delta,const auto& Barriers,FRefillThickness Cushion={}) {
            double Fraction=1.,Other=1.;
            V Normal=V::ZeroVector,Second=V::ZeroVector;
            for(const auto& Plane:Barriers) {
                const double H=Delta|Plane.Axis;
                const double Margin=Plane.Margin*Cushion.At(Plane.Axis);
                if(H<=Plane.Limit-Margin) continue;
                // Outside a finite slab the available radius is one.
                // Neither of the two active limits can tighten there.
                const double Weight=BearingAt(Plane,Delta,H);
                if(Weight==0.) continue;
                const double Clip=Cushion.Clip(Plane.Axis,H,Plane.Limit,Margin);
                const double Limit=FMath::Lerp(1.,Clip,Weight);
                if(Limit>=Other) continue;
                // Keep one contact per bearing. A row of coplanar
                // bricks must yield the same shape as one broad slab.
                if(Limit<Fraction) {
                    if((Normal|Plane.Axis)<.93) {Other=Fraction;Second=Normal;}
                    Fraction=Limit;
                    Normal=Plane.Axis;
                } else if((Normal|Plane.Axis)<.93) {
                    Other=Limit;
                    Second=Plane.Axis;
                }
            }
            if(Other<1.&&ResidualPressure>0.) {
                // A fibre cannot run straight into a dihedral corner.
                // Blend the two constraints from the inside over the
                // loaded thickness. Tangent to each face at the ends,
                // bounded by both faces throughout the turn.
                const double Angle=1.-FMath::Square(Normal|Second);
                // Round over half of the compressed layer. A 90 degree
                // corner loses (1 - 1/sqrt(2)) of that radius along
                // the diagonal, where the blend subtracts Width/4.
                const double Width=ResidualPressure*Angle*FMath::Min(.586*Fraction,1.21*(1.-Other));
                const double Across=Width-(Other-Fraction);
                if(Across>0.) Fraction-=.25*Across*Across/Width;
            }
            return Fraction;
        };
        auto FitMantle=[&](V Ray,FRefillThickness Cushion={}) {
            // The inner list assumes the standard margin. A deeper
            // recess can meet a face earlier, even inside the unit cube.
            const double Allowed=FitAgainst(Ray,Cushion.Rim>1.?Candidates(Ray):FitCandidates(Ray),Cushion);
            if(AuditSlides) checkf(FMath::IsNearlyEqual(Allowed,FitAgainst(Ray,Planes,Cushion),1.e-10),
                TEXT("Sector search changed a mantle clearance"));
            return Allowed;
        };
        // Measure the volume available to this radial contact solve
        // independently of the current pose. Sample equal solid angles
        // up to its query horizon, from the same centre as the skin.
        V OpenSide=V::ZeroVector;
        // Second moments of the cavity distinguish a broad slot from
        // a single tall crack with the same available volume.
        V XX=V::ZeroVector,XY=V::ZeroVector;
        double Confinement=0.;
        double DisplacedRadius=0.;
        if(Crushed) {
            // Integrate the part of an equal-volume ball that still
            // fits inside the contact planes. A new load has to move
            // the displaced tissue as fast as the surface moves in.
            const double TargetCube=3.*FMath::Max(0.,D.RestVolume-ArmVolume)/(4.*PI);
            double Space=0.,Inside=0.;
            V Bias=V::ZeroVector;
            constexpr int Samples=512;
            for(int j=0;j<Samples;j++) {
                const double Z=(2.*j+1.)/Samples-1.;
                const double W=FMath::Sqrt(1.-Z*Z);
                const V N(W*FMath::Cos(2.39996323*j),W*FMath::Sin(2.39996323*j),Z);
                const double Length=Horizon*FitMantle(N*Horizon);
                const double Cube=Length*Length*Length;
                Inside+=FMath::Min(Cube,TargetCube);
                Space+=Cube;
                const double Fourth=Length*Length*Length*Length;
                Bias+=N*Fourth;
                const double Fifth=Fourth*Length;
                XX+=N*N*Fifth;
                XY+=V(N.X*N.Y,N.Y*N.Z,N.X*N.Z)*Fifth;
            }
            DisplacedRadius=FMath::Pow(TargetCube,1./3.)-FMath::Pow(Inside/Samples,1./3.);
            const double Capacity=Space*4.*PI/(3.*Samples*D.RestVolume);
            const double Inverse=1./FMath::Max(Space,1.e-6);
            OpenSide=Bias*(.75*Inverse);
            XX=XX*(.6*Inverse)-OpenSide*OpenSide;
            XY=XY*(.6*Inverse)-V(OpenSide.X*OpenSide.Y,OpenSide.Y*OpenSide.Z,OpenSide.X*OpenSide.Z);
            FRefillOutlet::NormalizeRoom(XX,XY);
            // Share the pressure before the pose is clipped. In a narrow
            // pocket the opposite flank has to move as the loaded flank
            // moves, even on the first frame of an impact.
            Confinement=1.-FMath::SmoothStep(.85,2.38,Capacity);
            if(Street.Review&&Street.Demolition&&this==&Street.Player&&Street.Frame%4==0)
                UE_LOG(LogTemp,Display,TEXT("Pile room %.2f ratio %.4f centroid %s faces %d finite %d"),
                    Street.Time,Capacity,*OpenSide.ToCompactString(),Planes.Num(),Patches.Num());
        }
        // Conserve displaced tissue in the folds which still have room.
        // Loaded fibres can slide along the face of the nearest stone.
        // A newly uncovered side takes time to refill.
        const bool Transfer=Mobile&&Elastic&&!Enveloped;
        const double InwardTravel=FMath::Max(0.,DisplacedRadius-LastIndentRadius);
        LastIndentRadius=Transfer?DisplacedRadius:0.;
        // The socket only needs to reserve its lip while the arm is
        // actually out. On a closed mantle use the full muscle envelope.
        const bool OpenSocket=Tendon->IsVisible();
        const auto& MuscleFlow=OpenSocket?D.MantleFlow:D.CompressionFlow;
        auto PressureAt=[&](int i) {
            return Transfer&&OpenSocket?D.OpenPressure(i):MuscleFlow[i];
        };
        // A pressed core cannot regain volume along a blocked normal.
        // Steer the available material towards the measured free space.
        // Bound its speed in the material frame as the cavity changes.
        const double Deficit=FMath::SmoothStep(.04,.48,LostVolume);
        const FRefillOutlet Outlet(OpenSide,Confinement,Deficit);
        // A sideways shear can tuck the far shoulder all the way inside
        // the rigid core. Keep a material layer over the ball, along the
        // original rays of this posed animal. A nearer actual contact
        // still wins. The sole and the open tendon rim remain bound.
        const double Nucleus=.94*Radius()/Scale;
        const double BearingLoad=ShoulderLoad*ResidualPressure;
        const double RestRadius=Transfer?FMath::Pow(3.*D.RestVolume/(4.*PI),1./3.):0.;
        TArray<V> Relief;
        if(Transfer) {
            Relief.SetNumUninitialized(Pose.Num());
            if(Swell.Num()!=Pose.Num()) Swell.Init(FVector3f::ZeroVector,Pose.Num());
        } else Swell.Reset();
        // The pad drive pushes the chest into an actual obstruction.
        // Recover the bearing normal from the contacting hull so an
        // offset pole loads only one shoulder. A free stride cannot
        // retain this load just because the drive takes time to decay.
        const FBarrier* Brace=nullptr;
        double Thrust=.08;
        // A stopped core still carries momentum in the shoulders.
        // Feed the loaded patch through the same contact response as
        // a planted push. Require both the arriving wave and forward
        // shear against an actual surface. Free flight has no brace.
        const V CarryOver=Frame.InverseTransformVectorNoScale(Recoil)/Scale;
        const double Wave=FMath::SmoothStep(.003,.128,-double(Compression));
        const double BearingIn=FMath::SmoothStep(.024,.23,CarryOver|CompressionAxis);
        const V BearingDrive=Frame.InverseTransformVectorNoScale(Resistance)+
            CompressionAxis*(Wave*BearingIn);
        if(Mobile&&!Crushed&&!Enveloped&&BearingDrive.SizeSquared()>.0064) {
            for(const auto& Plane:Planes) {
                // The door can fold before the shoulder arrives. A
                // resting torso cannot reach it, but a fold carrying
                // inertia still can. Only spend the actual normal travel.
                const double Ahead=FMath::Max(.0,CarryOver|Plane.Axis)*Wave;
                const double Reach=(Plane.Limit-Ahead)*Scale/Radius();
                const double Effort=FMath::Min(1.,BearingDrive|Plane.Axis)*(1.-FMath::SmoothStep(1.01,1.21,Reach));
                if(Effort>Thrust&&FMath::Abs(Plane.Axis.Z)<.46) {Thrust=Effort;Brace=&Plane;}
            }
        }
        auto PatchDepth=[&](V At) {
            const V Offset=At-Center;
            const double Height=Offset|Brace->Axis;
            const double Side=V::VectorPlaneProject(Offset,Brace->Axis).Size();
            return Side<.41?Height-Brace->Limit:-DBL_MAX;
        };
        const bool MeasureBrace=Brace&&((Street.SidewalkRun&&this==&Street.Player)||
            (Street.CounterRun&&this==&Street.Rival));
        double BeforeBrace=-DBL_MAX;
        if(MeasureBrace) for(const V& At:Pose) BeforeBrace=FMath::Max(BeforeBrace,PatchDepth(At));
        // A plate can fold a free wrist long after the ankle solve.
        // Carry the last printed contact with the moving root. Let the
        // muscle spend one stroke recovering before fitting new loads.
        TConstArrayView<FProcMeshVertex> PriorFold;
        FTransform CarriedSkin=FTransform::Identity;
        if(Mobile&&Dt>0.&&PriorFrame&&SkinStep!=INDEX_NONE&&SkinStep+1==Street.Frame) {
            const auto* Last=Hide->GetProcMeshSection(0);
            if(Last&&Last->ProcVertexBuffer.Num()==Pose.Num()) {
                PriorFold=MakeConstArrayView(Last->ProcVertexBuffer);
                CarriedSkin=PriorFrame->GetRelativeTransform(Frame);
                CarriedSkin.SetTranslation(V::ZeroVector);
            }
        }
        const auto* History=LastPrint();
        auto PriorPointAt=[&](int Id) {
            return FPrint::Position(History,PriorFold,Id);
        };
        const double ReleasedPadStroke=PadSpeedLimit()*Dt/Scale;
        // Project the whole finite bound along the ankle's inward
        // normal. A print beyond its far support can keep all tangent
        // motion and spend only the gap back to that support.
        auto FarHeel=[&](const FBarrier& Plane,V From,V& Move) {
            if(Plane.HeelBounds<0) return false;
            const auto& Lip=HeelEdges[Plane.HeelBounds];
            const double Gap=(From|Plane.Axis)-Lip.Far;
            if(Gap<0.) return false;
            const double Into=-(Move|Plane.Axis);
            const double Room=FMath::Max(.0,Gap-.31/Scale);
            if(Into>Room&&Lip.Weight(From+Move)>0.) Move+=Plane.Axis*(Into-Room);
            return true;
        };
        // A print can lie between the broad faces but beyond the end.
        // Clip only the inward stroke on its own separating plane. The
        // old point includes root travel, unlike the carried recovery.
        auto EndHeel=[&](const FHeelEdge& Lip,int Id,V Held,V& Step) {
            if(!Lip.Known) return false;
            const V Anchor=Lip.ToMember.RotateVector(Held);
            const V Travel=Frame.GetLocation()-PriorFrame->GetLocation();
            V From=Anchor-Lip.ToMember.RotateVector(Frame.InverseTransformVector(Travel));
            const auto* Carrier=Lip.Carrier;
            V First=V::ZeroVector,Last=V::ZeroVector;
            if(Carrier) {
                const V OldWorld=PriorFrame->TransformPosition(PriorPointAt(Id));
                First=Carrier->Start.InverseTransformPositionNoScale(OldWorld);
                Last=Carrier->End.InverseTransformPositionNoScale(OldWorld+Travel);
                From=Anchor+(First-Last)/Scale;
            }
            const V Seat=Lip.Bounds.GetClosestPointTo(From);
            const V Out=(From-Seat).GetSafeNormal();
            const double Gap=(Anchor-Seat)|Out;
            if(Gap<=0.) return false;
            const V Axis=Lip.ToMember.UnrotateVector(Out);
            const double Into=-(Step|Axis);
            const double Room=FMath::Max(.0,Gap-.31/Scale);
            if(Into>Room) Step+=Axis*(Into-Room);
            // Translation is linear in this frame. For a rotating member,
            // both ends must also clear the whole intervening arc.
            double Bend=0.;
            if(Carrier&&Carrier->Start.GetRotation()!=Carrier->End.GetRotation()) {
                const V A[]={First},B[]={Last+Lip.ToMember.RotateVector(Step)*Scale};
                FBox Bounds(ForceInit);
                double RadiusSq=0.;
                FLimbMotion Sweep(Carrier->Start,Carrier->End);
                Sweep.Start.NormalizeRotation();
                Sweep.End.NormalizeRotation();
                Bend=.125*Sweep.ChordBend(A,B,Bounds,RadiusSq);
            }
            return FMath::Min((From-Seat)|Out,Gap+(Step|Axis))*Scale>Bend+FSkinPlane::Clearance;
        };
        auto SlideFibre=[&](V Start,V Request,int Leg,int Vertex) {
            // Strain relaxation acts on the same muscle as the ankle fit.
            // Limit its total recovery from the carried print, allowing
            // any extra clearance already forced by a hard contact.
            V FromOld=V::ZeroVector;
            double Share=0.;
            if(Crushed&&Leg>=0&&D.P[Vertex].Z<.59&&!Toes[Leg].Seated&&!Toes[Leg].Embedded&&!PriorFold.IsEmpty()) {
                FromOld=Center+Start-CarriedSkin.TransformPosition(PriorPointAt(Vertex));
                Share=D.PadInfluence(Vertex,false);
                const double Reach=FMath::Max(ReleasedPadStroke,FromOld.Size());
                const V Recovery=(FromOld+Request).GetClampedToMaxSize(Reach)-FromOld;
                Request=FMath::Lerp(Request,Recovery,Share);
            }
            auto SlideFoot=[&](V& Move) {
                if(Leg<0||D.P[Vertex].Z>=.59) return;
                const auto& Toe=Toes[Leg];
                const double Contact=D.PadInfluence(Vertex,Crushed&&Toe.Seated);
                const V From=Center+Start-Toe.Local;
                V Tangent=Move;
                for(const auto& Plane:Toe.Edges) {
                    if(Crushed&&!Toe.Seated&&!Toe.Embedded&&!PriorFold.IsEmpty()&&FarHeel(Plane,From,Tangent)) continue;
                    SlideAt(From,Tangent,Plane);
                }
                Move=FMath::Lerp(Move,Tangent,Contact);
            };
            V Move=Request;
            SlideFoot(Move);
            const V End=FBearingPatch::SlideFold(Start,Request,SlideMantle(Start,Move),Leg>=0,FitMantle,SlideFoot);
            // The tangent can turn a legal step away from the previous
            // print. Keep the paid portion along that same clear path.
            if(Share<=0.||V::DistSquared(End,Start-FromOld)<=FMath::Square(ReleasedPadStroke)) return End;
            const V Step=End-Start;
            const double Size=Step.Size();
            if(Size<=1.e-10) return End;
            const V Along=Step/Size;
            const double Paid=FLimbMotion::WireTravel(FromOld,Along,ReleasedPadStroke,Size);
            return End-Along*((Size-Paid)*Share);
        };
        ParallelFor(TEXT("MantleClearance"),Pose.Num(),1536,[&](int i) {
            const V BeforeLoad=Pose[i]-Center;
            const V Fibre=(Transfer||Brace)?PressureAt(i):V::ZeroVector;
            V Delta=BeforeLoad;
            if(Brace) Delta+=FBearingPatch::DriveShoulder(Delta,Brace->Axis,Brace->Limit,Fibre,Thrust,
                [&](V End,double Height) {return BearingAt(*Brace,End,Height);});
            double Fit=1.;
            if(Elastic) {
                V Flow=V::ZeroVector;
                double Stress=0.,Peak=0.;
                for(const auto& Plane:Candidates(Delta)) {
                    const double H=Delta|Plane.Axis;
                    const double Depth=H-Plane.Limit*(.79+.21*Plane.Crown);
                    if(Depth<=0.) continue;
                    const double Weight=BearingAt(Plane,Delta,H);
                    if(Weight==0.) continue;
                    const V Tangent=Delta-Plane.Axis*H;
                    // Push along the loaded normal and preserve thickness
                    // in the unconstrained directions. Taper along the
                    // edges so that the shoulder can roll under the load.
                    const double Push=Depth*Depth/(Depth+.18)*Weight;
                    // Move a fold away from the contact along the
                    // surface normal. Keep the unsupported side broad
                    // when only the upper surface is bearing weight.
                    Flow+=((Tangent*.57)-Plane.Axis*.83)*Push;
                    Stress+=Push;
                    Peak=FMath::Max(Peak,Push);
                }
                // The same load can arrive through many tiles of one
                // wall. Transfer the pressure once, with neighbouring
                // normals sharing the shear. A pile of aligned faces
                // must not squeeze the core thinner than its closest face.
                if(Stress>0.) Flow*=Peak/Stress;
                // Move both sides of each connected muscle together.
                // Keep the constrained mouth rim and planted pads fixed.
                if(Transfer) Flow+=Outlet.Carry*FMath::Min(1.,Fibre.Size()*2.);
                const V Prior(YieldOffset[i]);
                const V New=Flow.GetClampedToMaxSize(.62)*ResidualPressure;
                // Another face may still be touching as the roof lifts.
                // A shrinking displacement is unloading, even then.
                const V Offset=FMath::Lerp(Prior,New,New.SizeSquared()>Prior.SizeSquared()?Pull:Free);
                YieldOffset[i]=FVector3f(Offset);
                Delta+=Offset;
                // The normal reduction is a conservative final contact
                // solve even at a junction of several oblique hulls.
                // The load is borne by a whole muscle belly, including its
                // recesses. Independent radial clipping projects them all
                // onto the same plane. Use a smooth enclosing section as
                // the pressure surface so inner folds keep their depth.
                const double Reach=FMath::Max(.16,Delta.Size());
                const double Belly=FMath::Max(0.,1.-FMath::Square((D.P[i].Z-1.08)*.91));
                const double Envelope=FMath::Max(Reach,.89+.34*Belly);
                const double Bearing=FMath::Lerp(1.,Envelope/Reach,.74*ResidualPressure);
                double Closest=0.;
                bool TouchesLip=false;
                V PressureAxis=V::ZeroVector;
                for(const auto& Plane:Candidates(Delta)) {
                    const double H=Delta|Plane.Axis;
                    if(H<=0.) continue;
                    const double Weight=BearingAt(Plane,Delta,H);
                    if(Weight==0.) continue;
                    TouchesLip|=H>Plane.Limit-Plane.Margin;
                    const double Ratio=H*FMath::Lerp(Bearing,1.,.64*Plane.Crown)/Plane.Limit*Weight;
                    Closest=FMath::Max(Closest,Ratio);
                    PressureAxis+=Plane.Axis*FMath::Square(FMath::Max(0.,Ratio-.54));
                }
                Fit=1./FMath::Sqrt(FMath::Sqrt(1.+FMath::Square(Closest*Closest)));
                if(Fit<.97) {
                    // A radial projection pulls the two sides together
                    // under a flat roof. Return the tangential motion as
                    // far as the neighbouring barrier planes allow.
                    const V Normal=PressureAxis.GetSafeNormal();
                    const V Along=V::VectorPlaneProject(Delta,Normal);
                    const double Restore=.74*FMath::SmoothStep(.03,.31,1.-Fit);
                    Delta+=Along*((1./Fit-1.)*Restore);
                }
                // A fold can reach a finite lip at low bearing weight.
                // Use the same tapered clearance there even before the
                // load is deep enough to spread the tissue sideways.
                if(TouchesLip||Fit<.97) Fit*=FitMantle(Delta*Fit);
            } else Fit=FitMantle(Delta);
            // Exact critically damped return in the material frame.
            // A slab can add pressure immediately. When it leaves,
            // unloading starts from rest and takes several frames to peak.
            const double Slope=RecoveryRate[i]+Frequency*Indent[i];
            const double Released=(Indent[i]+Slope*Dt)*Release;
            const double Retained=FMath::Max(1.-Fit,Released);
            RecoveryRate[i]=Released<=1.-Fit?0.f:float((RecoveryRate[i]-Frequency*Slope*Dt)*Release);
            Indent[i]=Retained;
            V Point=Center+Delta*(1.-Retained);
            // The nucleus resists compression of the central muscle.
            // Resolve it in that frame before blending the seated pad.
            // Refitting a planted toe from the torso can pull it back
            // across a step while its neighbour stays on the tread.
            if(Transfer&&BearingLoad>0.) {
                // The spring displacement can carry a fold across the
                // centre. Its loaded direction no longer says which side
                // of the nucleus this muscle belongs on.
                const V RestRay=BeforeLoad-Tissue.Sample(D.P[i]);
                const double Reach=RestRay.Size();
                if(Reach>.09) {
                    const V Axis=RestRay/Reach;
                    const double Cover=FMath::Min(Nucleus,Reach*.86);
                    const double Inset=Cover-((Point-Center)|Axis);
                    if(Inset>0.&&!Fibre.IsNearlyZero()) {
                        const double Bound=FMath::Min(1.,Fibre.Size()*3.);
                        const V OffsetFromCore=Point-Center+Axis*Inset;
                        const V Supported=Center+OffsetFromCore*FitMantle(OffsetFromCore);
                        Point=FMath::Lerp(Point,Supported,Bound*BearingLoad);
                    }
                }
            }
            const int Bone=D.Bones[i].R;
            if(Mobile&&Bone&&Bone<=12&&D.P[i].Z<.59) {
                const int Leg=(Bone-1)/3;
                const auto& Toe=Toes[Leg];
                if(!(Severed&(1<<Leg))) {
                    V Relative=Pose[i]-Toe.Local;
                    TOptional<V> PriorSole;
                    const bool Pinned=Crushed&&!Toe.Seated;
                    if(!PriorFold.IsEmpty()&&(Pinned||(Bone%3==0&&PriorJoints.IsValidIndex(Leg)))) {
                        V Held=CarriedSkin.TransformPosition(PriorPointAt(i))-Toe.Local;
                        if(!Pinned) {
                            // A tread carries a seated ankle. A free ankle
                            // can step away while the stretched pad recovers.
                            // Subtract the previous joint motion in both cases.
                            V JointNow=Pads[Leg].Joint.TransformPositionNoScale(Rest[i]);
                            V JointBefore=PriorJoints[Leg].TransformPositionNoScale(Rest[i]);
                            // Intake moves the anatomical target. Charge only
                            // the remaining skin recovery to the muscle. A
                            // broken bite cannot pay a reverse throw.
                            if(Enveloped>0.f) {
                                JointNow=InThroat(JointNow,IntakePose);
                                JointBefore=InThroat(JointBefore,SkinIntake);
                            }
                            Held+=JointNow-CarriedSkin.TransformPosition(JointBefore);
                            PriorSole=Held;
                        } else Relative=Held+(Relative-Held).GetClampedToMaxSize(ReleasedPadStroke);
                    }
                    // A solid that swallowed the ankle can revoke
                    // the earlier probe before this fold is applied.
                    if(Toe.Seated&&!Toe.SeatShift.IsZero()) {
                        const double Span=V::Distance(D.P[i],Toe.PatchOrigin);
                        // Carry the adjacent digits and the heel with
                        // the pad, fading the shear into the calf.
                        Relative+=Toe.SeatShift*(1.-FMath::SmoothStep(.027,.43,Span));
                    }
                    if(Toe.Press>0.) {
                        // Pressure flattens the palm against the wall
                        // and spreads the displaced tissue out over
                        // the tread. Keep the centre of contact fixed.
                        const V ToPalm=Toe.Local+Relative-Toe.Palm;
                        const double PadHeight=ToPalm|Toe.Out;
                        const double Pressure=Toe.Press*(1.-FMath::SmoothStep(.13,.41,ToPalm.Size()));
                        const V Tangent=V::VectorPlaneProject(ToPalm,Toe.Out);
                        // The wrist shears over the fixed palm. The
                        // loaded outer pads fan out most at the heel.
                        const double Height=FMath::Clamp(PadHeight,.0,.19);
                        Relative+=Pressure*(Tangent*.425-Toe.Out*Height*.52-
                            Toe.Shear*Height*.38);
                    } else if(!Toe.Peel.IsZero()) {
                        // Adhesion belongs to the same material points
                        // as the wrist turns. Projecting onto the old
                        // wall normal instead grabbed the side of the
                        // rotating foot and pulled it through the post.
                        const V FromPalm=D.P[i]-Toe.PatchOrigin;
                        const double PadWidth=FromPalm.Size2D();
                        const double TissueDepth=FMath::Max(.0,FromPalm.Z);
                        const double Edge=(1.-FMath::SmoothStep(.045,.235,PadWidth))*
                            (1.-FMath::SmoothStep(.012,.153,TissueDepth));
                        // Adhesion has only the gap left after this stroke.
                        const double Room=FMath::Max(.0,((Toe.Local+Relative-Toe.Palm)|Toe.Out)-.31/Scale);
                        const double NormalDraw=FMath::Max(1.e-8,-(Toe.Peel|Toe.Out));
                        Relative+=Toe.Peel*FMath::Min(Edge,Room/NormalDraw);
                    }
                    V Fitted=Relative*FitAgainst(Relative,Toe.Edges);
                    // The ankle can be on the other side of a thin member.
                    // Keep the carried heel on its approach side instead
                    // of pulling it through to the ankle's tangent.
                    if(Pinned&&!Toe.Embedded&&!PriorFold.IsEmpty()&&Fitted!=Relative) {
                        const V OldHeel=CarriedSkin.TransformPosition(PriorPointAt(i))-Toe.Local;
                        if(V::DistSquared(OldHeel,Fitted)>FMath::Square(ReleasedPadStroke)) {
                            V Step=Relative-OldHeel;
                            bool UsedEnd=false;
                            auto SeatStroke=[&](V& Move,const V* Goal=nullptr) {
                                for(const auto& Plane:Toe.Edges) {
                                    auto Active=[&](V Ray) {
                                        const double H=Ray|Plane.Axis;
                                        return H>Plane.Limit-Plane.Margin&&BearingAt(Plane,Ray,H)>0.;
                                    };
                                    if(!Active(Relative)&&(!Goal||!Active(*Goal))) continue;
                                    if(FarHeel(Plane,OldHeel,Move)) continue;
                                    if(Plane.HeelBounds<0||D.PadInfluence(i,false)<1.||
                                       !EndHeel(HeelEdges[Plane.HeelBounds],i,OldHeel,Move)) return false;
                                    UsedEnd=true;
                                }
                                return true;
                            };
                            if(SeatStroke(Step)) {
                                // Clipping against another member must not spend that gap again.
                                const V Goal=OldHeel+Step;
                                V Check=Step;
                                if(!UsedEnd||Toe.Edges.Num()==1||
                                   (SeatStroke(Check,&Goal)&&Check.Equals(Step,1.e-10))) Fitted=Goal;
                            }
                        }
                    }
                    if(PriorSole&&V::DistSquared(*PriorSole,Fitted)>FMath::Square(ReleasedPadStroke)) {
                        // Recover toward the compressed print. Applying the
                        // soft layer to the carried position each tick also
                        // retracts the tangent. Check the actual step against
                        // the hard faces in case a lip intercepted the path.
                        V Step=*PriorSole+(Fitted-*PriorSole).GetClampedToMaxSize(ReleasedPadStroke);
                        // A slab can leave two neighbours a whole print apart.
                        // Let the trailing stitch catch up before the nearer
                        // end pulls away. Both still have just one stroke.
                        if(Transfer&&Toe.PrintRadius2>0.&&PriorSole->SizeSquared()>Toe.PrintRadius2&&
                           D.P[i].Z<.18&&D.Fan[i].X!=Toe.BearingFan) {
                            Step=FLimbMotion::ReleaseSeat(*PriorSole,Step,[&](auto Allow) {
                                for(int j=D.StretchOffset[i];j<D.StretchOffset[i+1];++j) {
                                    const auto& Link=D.StretchEdges[j];
                                    const int Peer=Link.Vertex;
                                    if(!(OpenSocket?Link.Open:Link.Closed)||D.Bones[Peer].R!=Bone||D.P[Peer].Z>=.18) continue;
                                    const V PriorPoint=PriorJoints[Leg].TransformPositionNoScale(Rest[Peer]);
                                    const V Other=Pads[Leg].Joint.TransformPositionNoScale(Rest[Peer])-Toe.Local+
                                        CarriedSkin.TransformVector(PriorPointAt(Peer)-PriorPoint);
                                    const double Limit2=FMath::Square(double(Street.Tune.FibreStretch))*Link.RestSquared+.000036;
                                    if(V::DistSquared(*PriorSole,Other)>FMath::Max(Toe.PrintRadius2,Limit2)) Allow(Other,Limit2);
                                }
                            });
                        }
                        Fitted=Step*FitAgainst(Step,Toe.Edges,FRefillThickness{0.});
                    }
                    const V Pad=Toe.Local+Fitted;
                    // A seated heel and the chest can be on opposite
                    // sides of a ledge. Blend their two contact solutions
                    // once along the whole shin. Multiplying two release
                    // curves concentrated the shear in one row of skin.
                    const bool BearingWeight=Crushed&&Toe.Seated;
                    const double Bearing=D.PadInfluence(i,BearingWeight);
                    Point=FMath::Lerp(Point,Pad,Bearing);
                    // A point can be clear on both sides of a ledge,
                    // yet the straight blend between them cuts through
                    // the corner. Project the blended shin onto a
                    // supporting plane between those of the same hull.
                    // Give the nearer face more weight as the calf rolls
                    // over the corner, keeping the other side free.
                    if(Toe.Embedded&&Bearing>0.) {
                        // A free print can still be on the far side of the
                        // panel that trapped the ankle. Slide from the last
                        // print before fitting the connected faces and sweep.
                        // A new radial projection can cross the whole panel.
                        if(Pinned&&!PriorFold.IsEmpty()) {
                            const V Origin=CarriedSkin.TransformPosition(PriorPointAt(i));
                            Point=Center+SlideFibre(Origin-Center,Point-Origin,Leg,i);
                        } else Point=Center+(Point-Center)*FitMantle(Point-Center);
                    }
                    // Coping and the projecting flashing can meet the
                    // same fold. Resolve the neighbouring plane again
                    // only if one of the contacts moved the vertex.
                    if(Bearing>0.&&Bearing<1.) for(int Iteration=0;Iteration<3;++Iteration) {
                        bool Moved=false;
                        for(const auto& Face:Toe.Corners) {
                            const double OutPad=((Point-Toe.Local)|Face.Pad)-Face.SoleLimit;
                            const double OutBody=((Point-Center)|Face.Chest)-Face.ChestLimit;
                            V Shift=FSkinPlane::CornerStep(Face.Pad,Face.Chest,OutPad,OutBody);
                            if(Face.HeelBounds>=0&&!Shift.IsZero())
                                Shift*=HeelEdges[Face.HeelBounds].Weight(Point-Toe.Local);
                            if(Shift.IsZero()) continue;
                            Moved=true;
                            Point-=Shift;
                        }
                        if(!Moved||Toe.Corners.Num()<2) break;
                    }
                }
            }
            Pose[i]=Point;
            if(Transfer) {
                Relief[i]=V::ZeroVector;
                // Retain the fibre direction of the original muscle.
                // Directions from a collapsed patch back to the core
                // can diverge sharply even across adjacent vertices.
                // Relief is scaled by the positive work along the fibre.
                // A fixed sole or closed rim has exactly zero flow.
                if(Fibre.IsZero()) return;
                const V Current=Point-Center;
                // Start where the load held this fold last frame.
                // Lifting a slab cannot release all the latent pressure
                // into a newly free direction in one solver step.
                const V Prior(Swell[i]);
                const double MobileFraction=FMath::Min(1.,Fibre.Size()*2.);
                const double Driving=Outlet.Driving;
                // Slide towards the broadest open plane. Remove the
                // axial component so a thin upright slit cannot pull
                // a single tuft of fibres into a spike.
                const V Axis=Fibre.GetSafeNormal();
                const V Spread=Outlet.SlideArea(Axis,XX,XY);
                // Carry the displaced volume around the contacting edge.
                // A loaded corner needs room on the opposite side even
                // after the nearest surface has reached its limit.
                const V Refill=Outlet.Refill(Fibre,Axis,Spread,V(YieldOffset[i]),Current-BeforeLoad,
                    MobileFraction,ResidualPressure);
                // An incoming plate advects the unblocked tissue.
                // Receding plates leave it to the slower elastic return.
                const double Stroke=Dt*(1.37+1.91*Driving+2.63*Confinement)+InwardTravel*MobileFraction;
                // The thickest muscle ridges take the load first.
                // Keep the hollow between them as the torso swells.
                // Redistribute the soft margin within the hard face,
                // using this animal's own volume as the neutral radius.
                const V Sculpt=D.P[i]-V(-.04,0.,1.08);
                const double Recess=FMath::Clamp((RestRadius-Sculpt.Size())*2.,
                    -FRefillThickness::RecessLimit,FRefillThickness::RecessLimit);
                // A tangent slide seats the whole patch at the same
                // height. Keep the most compressed part close to the
                // face and carry the excess out along the shoulder.
                const double LoadShare=BearingLoad*MobileFraction;
                // Use the material direction before the slide. A pressed
                // centre moves sideways across the face. Measuring that
                // deflected ray treats the centre as a second rim.
                const auto Cushion=FRefillThickness::Loaded(Sculpt,1.+LoadShare*Recess,LoadShare);
                Relief[i]=Cushion.Advance(Current,Prior,Refill,Stroke,Horizon,Axis,SlideMantle,FitMantle);
                // Fit the loaded and inflated endpoints before solving volume.
                // Use a common tangent only where their chord meets the ball.
                // The mouth rim and planted soles have no flow. The final
                // sweep still owns moving and intervening triangle contacts.
                for(const auto& Ball:Cores) {
                    const V Empty=Pose[i]-Center,Full=Empty+Relief[i];
                    const V Near=FMath::ClosestPointOnSegment(Ball.Center,Empty,Full)-Ball.Center;
                    if(Near.SizeSquared()>=Ball.W*Ball.W) continue;
                    const V Out=Near.GetSafeNormal(1.e-12,(-Ball.Center).GetSafeNormal());
                    auto Seat=[&](V At) {
                        const double Need=Ball.W-((At-Ball.Center)|Out);
                        return Need>0.?At+SlideMantle(At,Out*Need):At;
                    };
                    const V Base=Seat(Empty);
                    Pose[i]=Center+Base;
                    Relief[i]=Seat(Full)-Base;
                }
            }
        });
        PawStage(TEXT("fit"));
        // A planted foot and the chest can clear opposite sides of a
        // hook. Use one tangent for the intervening shin so that a
        // triangle joining their two pressure fields cannot straddle it.
        auto ClearShins=[&]() {
            if(!Mobile||Shafts.IsEmpty()) return;
            for(int Leg=0;Leg<4;Leg++) {
                const auto& Rings=D.Calves[Leg];
                if((Severed&(1<<Leg))||Rings.IsEmpty()) continue;
                V Low=V::ZeroVector,High=V::ZeroVector;
                int FeetCount=0,TopCount=0;
                for(const auto& Sample:Rings) {
                    if(Sample.Section<2) {Low+=Pose[Sample.Vertex];FeetCount++;}
                    if(Sample.Section>=4) {High+=Pose[Sample.Vertex];TopCount++;}
                }
                if(!FeetCount||!TopCount) continue;
                Low/=FeetCount; High/=TopCount;
                for(const auto& Rod:Shafts) {
                    const double Gap=Rod.Radius+.55/Scale;
                    V BonePoint,Metal;
                    FMath::SegmentDistToSegmentSafe(Low,High,Rod.A,Rod.B,BonePoint,Metal);
                    if(V::DistSquared(BonePoint,Metal)>FMath::Square(.39+Gap)) continue;
                    const V Normal=(BonePoint-Metal).GetSafeNormal(1.e-9,(Center-Metal).GetSafeNormal());
                    const FSteelContact Contact{Rod.A,Rod.B,Metal,Normal,Gap,.017,.117};
                    for(const auto& Sample:Rings) Contact.SeatShin(D,Sample.Vertex,Pose,Transfer?&Relief:nullptr);
                }
            }
        };
        LostVolume=0.;
        if(Transfer) {
            // A narrow gap can separate two adjacent vertices by many
            // times the length of the fibres between them. Transfer the
            // excess tension along the sculpt's welded triangle edges.
            // Relax both the loaded pose and its pressure target, then
            // solve volume once on those two admissible surfaces.
            {
                TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_LoadedFibreStrain);
                const bool SocketOpen=Tendon->IsVisible();
                const auto& Triangles=SocketOpen?D.Extended:D.Index;
                // The two admissible surfaces are updated together.
                // Exchange buffers after the workers join. A serial
                // copy of the entire skin per pass adds no information.
                TArray<V> NextPose,NextRelief;
                NextPose.SetNumUninitialized(Pose.Num());
                NextRelief.SetNumUninitialized(Pose.Num());
                // Record the excess stretch on the same pair of surfaces
                // before and after the solve so different falls cannot
                // be mistaken for an improvement in the skin itself.
                const bool Observe=Street.Review&&Street.Demolition&&this==&Street.Player&&Street.Frame%4==0;
                const double StretchLimit2=FMath::Square(double(Street.Tune.FibreStretch));
                // Keep the 1.8x reference fixed in review metrics even
                // when a live tuning experiment changes the solver.
                auto Excess=[&](double& Peak) {
                    double Work=0.;
                    if(Observe) for(int k=0;k<Triangles.Num();++k) {
                        const int a=Triangles[k],b=Triangles[k%3==2?k-2:k+1];
                        const double Limit=FMath::Sqrt(3.24*V::DistSquared(D.P[a],D.P[b])+.000036);
                        const V Edge=Pose[b]-Pose[a];
                        Peak=FMath::Max(Peak,FMath::Max(Edge.Size(),(Edge+Relief[b]-Relief[a]).Size())-Limit);
                        Work+=FMath::Square(FMath::Max(0.,Edge.Size()-Limit));
                        Work+=FMath::Square(FMath::Max(0.,(Edge+Relief[b]-Relief[a]).Size()-Limit));
                    }
                    return Work;
                };
                double BeforePeak=0.,AfterPeak=0.;
                const double StartStrain=Excess(BeforePeak);
                // Pressure at one sharp edge matters even when most of
                // the surrounding volume is empty. Couple the stretched
                // edge to its whole fan according to the work in it.
                // An isolated edge can pin the hide before the core
                // contracts. Tension lasts through the elastic rebound,
                // even with spare volume on the opposite flank.
                const double PinLoad=FMath::Max3(BearingLoad,Confinement,.57*ResidualPressure);
                // FitAgainst has already compressed the skin. Constrain
                // the incremental slide against each contact normal.
                // Reapplying radial compression here would pin a fold
                // even when the fibre pulls parallel to the stone.
                const double Response=.49*FMath::Sqrt(PinLoad);
                const int Passes=1+FMath::RoundToInt32(3.*PinLoad);
                // A few fibres can remain stretched across a sharp edge.
                // Keep the work local to that fold and its neighbours.
                TArray<uint8> Loaded;
                Loaded.SetNumZeroed(Pose.Num());
                auto RelaxVertex=[&](int i,bool Collect) {
                    NextPose[i]=Pose[i];
                    NextRelief[i]=Relief[i];
                    // A shin can slide along the fascia even though
                    // it cannot inflate. Lock the sole to its solved
                    // support, then free the connective tissue above it.
                    const int Bone=D.Bones[i].R;
                    const int Leg=Bone>0&&Bone<=12?(Bone-1)/3:INDEX_NONE;
                    const bool Calf=Leg>=0&&!(Severed&(1<<Leg))&&D.P[i].Z<.78;
                    const double Slide=Calf?(Pads[Leg].Support.IsValid()?FMath::SmoothStep(.042,.23,D.P[i].Z):1.)*
                        (1.-D.Weights[i].A/255.):0.;
                    // An open socket cannot inflate independently of
                    // the arm. It can still slide as a unit with the
                    // contacted skin. Join binds to this solved rim.
                    // A fold can slide along the thigh even where it
                    // cannot inflate. Otherwise the rigid end of a
                    // skin weight transition pins the whole edge.
                    // Keep the sole anchored, independent of which
                    // bone owns a vertex at that transition.
                    const double Shear=FMath::SmoothStep(.11,.42,D.P[i].Z);
                    const double Mobility=FMath::Min(1.,FMath::Max3(Slide,Shear,D.CompressionFlow[i].Size()*3.));
                    if(Mobility<.001) return false;
                    V Shift=V::ZeroVector,SpreadShift=V::ZeroVector;
                    double Hits=0.,FullHits=0.;
                    const int End=D.StretchOffset[i+1];
                    for(int k=D.StretchOffset[i];k<End;++k) {
                        const auto& Link=D.StretchEdges[k];
                        const int Weight=SocketOpen?Link.Open:Link.Closed;
                        if(!Weight) continue;
                        const double Limit2=StretchLimit2*Link.RestSquared+.000036;
                        const int j=Link.Vertex;
                        const V Step=Pose[j]-Pose[i];
                        auto PullEdge=[&](V Edge,V& Move,double& Count) {
                            const double Square=Edge.SizeSquared();
                            if(Square>Limit2) {
                                const double SpanLength=FMath::Sqrt(Square);
                                const double Stretch=SpanLength-FMath::Sqrt(Limit2);
                                if(Collect&&Stretch>.079) Loaded[i]=1;
                                Move+=Edge*(Weight*Stretch*Stretch/SpanLength);
                                Count+=Weight*Stretch;
                            }
                        };
                        PullEdge(Step,Shift,Hits);
                        PullEdge(Step+Relief[j]-Relief[i],SpreadShift,FullHits);
                    }
                    if(!Hits&&!FullHits) return false;
                    const double Gain=Response*Mobility;
                    V Empty=Pose[i]-Center,Full=Empty+Relief[i];
                    auto Relax=[&](V Start,V Target) {
                        return SlideFibre(Start,(Target*Gain).GetClampedToMaxSize(.21),Calf?Leg:INDEX_NONE,i);
                    };
                    if(Hits) Empty=Relax(Empty,Shift/Hits);
                    if(FullHits) Full=Relax(Full,SpreadShift/FullHits);
                    NextPose[i]=Center+Empty;
                    NextRelief[i]=Full-Empty;
                    return true;
                };
                // A Jacobi pass reads this vertex and its one-ring only.
                // If none had a pull last pass, both surface buffers
                // already agree here and no edge can have grown. Keep
                // even blocked pulls active for the final load test.
                TArray<uint8> Pulled,NextPulled;
                if(Passes>1) {
                    Pulled.SetNumUninitialized(Pose.Num());
                    NextPulled.SetNumUninitialized(Pose.Num());
                }
                for(int Pass=0;Pass<Passes;++Pass) {
                    const bool LastPass=Pass+1==Passes;
                    ParallelFor(TEXT("TissueEdgeStrain"),Pose.Num(),1536,[&](int i) {
                        if(Pass&&!Pulled[i]) {
                            int k=D.StretchOffset[i];
                            const int End=D.StretchOffset[i+1];
                            while(k<End&&!Pulled[D.StretchEdges[k].Vertex]) ++k;
                            if(k==End) {
                                if(!LastPass) NextPulled[i]=0;
                                return;
                            }
                        }
                        const bool Active=RelaxVertex(i,LastPass);
                        if(!LastPass) NextPulled[i]=Active;
                    });
                    Swap(Pose,NextPose);
                    Swap(Relief,NextRelief);
                    Swap(Pulled,NextPulled);
                }
                TArray<int,TInlineAllocator<256>> Fold;
                for(int i=0;i<Loaded.Num();++i) if(Loaded[i]) Fold.Add(i);
                if(!Fold.IsEmpty()) {
                    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_TightFold);
                    const int Stretched=Fold.Num();
                    for(int n=0;n<Stretched;++n) {
                        const int i=Fold[n];
                        for(int k=D.StretchOffset[i];k<D.StretchOffset[i+1];++k) {
                            const auto& Link=D.StretchEdges[k];
                            if(!(SocketOpen?Link.Open:Link.Closed)||Loaded[Link.Vertex]) continue;
                            Loaded[Link.Vertex]=1;
                            Fold.Add(Link.Vertex);
                        }
                    }
                    double PeakIn=0.,PeakOut=0.;
                    const double WorkIn=Excess(PeakIn);
                    for(int Pass=0;Pass<5;++Pass) {
                        ParallelFor(TEXT("TissueLocalStrain"),Fold.Num(),512,[&](int n) {
                            RelaxVertex(Fold[n],false);
                        });
                        for(int i:Fold) {
                            Pose[i]=NextPose[i];
                            Relief[i]=NextRelief[i];
                        }
                    }
                    if(Observe) {
                        const double WorkOut=Excess(PeakOut);
                        UE_LOG(LogTemp,Display,TEXT("Fold strain %.2f nodes %d of %d work %.4f to %.4f peak cm %.2f to %.2f"),
                            Street.Time,Fold.Num(),Pose.Num(),WorkIn,WorkOut,PeakIn*Scale,PeakOut*Scale);
                    }
                }
                // The pad and the body may have rotated away from each
                // other under load. Transport each muscle section along
                // its final axis, sliding along steel and concrete. Keep
                // the same volume solve and the same planted sole.
                // The scan assigns each calf to one sole bone. The
                // ordered sums within a leg stay serial. Other legs
                // read and write disjoint pose and relief vertices.
                auto TransportLeg=[&](int Leg) {
                    if(Severed&(1<<Leg)) return;
                    // Refill changes the calf's centre line. A bend taken
                    // from the empty pose can fold the full ankle flat.
                    // Transport both pressure endpoints on their own axes.
                    auto Transport=[&](TArray<V>& Mesh) {
                        D.SettleCalf(Mesh,NextPose,Leg,StretchLimit2,SocketOpen,[&](int i,V Target) {
                            const V Move=(Target-Mesh[i]).GetClampedToMaxSize(.18);
                            return Center+SlideFibre(Mesh[i]-Center,Move,Leg,i);
                        });
                    };
                    const auto& Rings=D.Calves[Leg];
                    for(const auto& Sample:Rings) {
                        const int i=Sample.Vertex;
                        NextRelief[i]=Pose[i]+Relief[i];
                        // Include stationary neighbours just above and
                        // below the sleeve. The other legs own their
                        // own endpoints in this parallel pass.
                        if(Sample.Influence>0.) for(int k=D.StretchOffset[i];k<D.StretchOffset[i+1];++k) {
                            const int j=D.StretchEdges[k].Vertex;
                            if(D.Bones[j].R==D.Bones[i].R) NextRelief[j]=Pose[j]+Relief[j];
                        }
                    }
                    Transport(Pose);
                    Transport(NextRelief);
                    for(const auto& Sample:Rings) {
                        const int i=Sample.Vertex;
                        Relief[i]=NextRelief[i]-Pose[i];
                    }
                };
                double PriorWidth[4]{};
                if(Observe) for(int Leg=0;Leg<4;Leg++) if(!(Severed&(1<<Leg)))
                    PriorWidth[Leg]=D.AnkleDiameter(Pose,Leg);
                TArray<V> SerialLegs,SerialRelief;
                if(AuditSlides) {SerialLegs=Pose;SerialRelief=Relief;}
                ParallelFor(TEXT("TissueCalf"),4,1,TransportLeg);
                if(AuditSlides) {
                    Swap(Pose,SerialLegs);Swap(Relief,SerialRelief);
                    for(int Leg=0;Leg<4;++Leg) TransportLeg(Leg);
                    checkf(SerialLegs==Pose&&SerialRelief==Relief,TEXT("Parallel calf motion changed a loaded surface"));
                    Swap(Pose,SerialLegs);Swap(Relief,SerialRelief);
                }
                if(Observe) for(int Leg=0;Leg<4;Leg++) if(!(Severed&(1<<Leg)))
                    UE_LOG(LogTemp,Display,TEXT("Calf load %.2f foot %d width %.2f to %.2f"),
                        Street.Time,Leg,PriorWidth[Leg]*Scale,D.AnkleDiameter(Pose,Leg)*Scale);
                ClearShins();
                if(Observe) {
                    const double EndStrain=Excess(AfterPeak);
                    UE_LOG(LogTemp,Display,TEXT("Tissue stretch %.2f before %.5f after %.5f peak cm %.2f to %.2f"),
                        Street.Time,StartStrain,EndStrain,BeforePeak*Scale,AfterPeak*Scale);
                }
            }
            const bool Extended=Tendon->IsVisible();
            const V Origin=Extended?Frame.InverseTransformPosition(Socket(D.Rims[0])):Center;
            PawStage(TEXT("strain"));
            const double Tension=FScan::Pressurize(Pose,Relief,Extended?D.Extended:D.Index,Origin,
                D.RestVolume-ArmVolume,0.,1.,&LostVolume);
            if(Street.Review&&Street.Demolition&&this==&Street.Player&&Street.Frame%4==0) {
                // Check the actual submitted skin independently of the
                // two pressure endpoints. A large edge at full refill
                // may not be present at this frame's working pressure.
                double Worst=0.;
                int First=0,Second=0;
                const auto& Drawn=Extended?D.Extended:D.Index;
                for(int k=0;k<Drawn.Num();k++) {
                    const int A=Drawn[k],B=Drawn[k%3==2?k-2:k+1];
                    const double Extra=V::Distance(Pose[A],Pose[B])-
                        FMath::Sqrt(3.24*V::DistSquared(D.P[A],D.P[B])+.000036);
                    if(Extra>Worst) {Worst=Extra;First=A;Second=B;}
                }
                UE_LOG(LogTemp,Display,TEXT("Loaded skin %.2f actual %.2f cm tension %.3f link %d-%d height %.2f %.2f freedom %.3f %.3f"),
                    Street.Time,Worst*Scale,Tension,int(D.Bones[First].R),int(D.Bones[Second].R),
                    D.P[First].Z,D.P[Second].Z,PressureAt(First).Size(),PressureAt(Second).Size());
                UE_LOG(LogTemp,Display,TEXT("Pressure fit %.2f bulk %.5f arm %.5f"),
                    Street.Time,1.-LostVolume*(1.-ArmVolume/D.RestVolume),ArmVolume/D.RestVolume);
            }
            for(int i=0;i<Relief.Num();i++) Swell[i]=FVector3f(Relief[i]*Tension);
        }
        if(!Transfer) {
            ClearShins();
            PawStage(TEXT("strain"));
        }
        // A sustained shove recruits tissue on the back of the
        // shoulder. Recover any excess volume there without pulling
        // the contacting folds, the planted toes or the socket loose.
        double Draw=0.;
        if(Brace&&!Transfer) {
            Relief.SetNumUninitialized(Pose.Num());
            for(int i=0;i<Pose.Num();i++) {
                const double Reach=(Pose[i]-Center)|Brace->Axis;
                Relief[i]=MuscleFlow[i]*(1.-FMath::SmoothStep(.04,.67,Reach));
            }
            const bool Extended=Tendon->IsVisible();
            const V Origin=Extended?Frame.InverseTransformPosition(Socket(D.Rims[0])):Center;
            Draw=FScan::Pressurize(Pose,Relief,Extended?D.Extended:D.Index,Origin,
                D.RestVolume-ArmVolume,.19,0.);
        }
        PawStage(TEXT("refill"));
        // Unfurl before fitting the faces against rails and posts.
        // The gliding surface belongs to this skin. Fitting isolated
        // sail points last could thread a triangle through a mast.
        if(Spreading) {
            // The web moves the skin itself. Carry that intentional travel
            // into the free pose before any rails can pin the deployed hem.
            const TArray<V> Folded=Pose;
            Street.Web.Spread(*this,D);
            for(int i=0;i<Pose.Num();++i) FreeSurface[i]+=Pose[i]-Folded[i];
            // Share the chest tangent along the chord before seating
            // individual creases and hems.
            for(const auto& Press:SailRails) for(int i=0;i<Pose.Num();++i)
                if(D.P[i].Z>.91&&D.P[i].X<1.) Pose[i]=Press.Fit(Pose[i]);
        }
        // Press the loaded patch after skinning and before the corner
        // and swept face constraints. The ankle can span two faces.
        // Settle the actual toe on the one that supplies the reaction.
        auto SeatSole=[&](int k,V Contact,V Bearing,double Room) {
            const V Out=Frame.InverseTransformVectorNoScale(Bearing);
            const V Seat=Frame.InverseTransformPosition(Contact)+Out*(.31/Scale);
            int Nearest=INDEX_NONE;
            double Best=Room*Room;
            for(int j:D.Soles[k]) {
                const double Distance=V::DistSquared(Pose[j],Seat);
                if(Distance<Best) {Best=Distance;Nearest=j;}
            }
            if(Nearest==INDEX_NONE) {
                // The probe can land between the sculpted toes. The
                // final support check also accepts a different toe on
                // this face. Settle that toe only if its own projection
                // actually lands on the same body, inside the same stroke.
                if(!Toes[k].Seated) return;
                auto* Deck=Pads[k].Support.Get();
                if(!Deck) return;
                double Low=Room;
                for(int i:D.Soles[k]) {
                    const double Height=(Pose[i]-Seat)|Out;
                    if(Height<Low) {Low=Height;Nearest=i;}
                }
                const double ToFace=Low*Scale+.31;
                if(Nearest==INDEX_NONE||ToFace<=SoleRelief||ToFace>TreadGap) return;
                auto* Receiver=Deck->GetBodyInstance(NAME_None,true,Pads[k].Instance);
                const V SkinPoint=Frame.TransformPosition(Pose[Nearest]);
                const V Projected=SkinPoint-Bearing*ToFace;
                V HitPoint;
                if(!Receiver||Receiver->GetDistanceToBody(SkinPoint,HitPoint)<=0.||
                    !HitPoint.Equals(Projected,.01)) return;
            }
            const V Start=Pose[Nearest];
            // A planted foot already carries static friction. Only
            // compress it toward the bearing. Dragging its skin toward
            // the probe centre can pull a heel through a nearby jamb.
            const double Advance=(Start-Seat)|Out;
            if(Advance<=0.) return;
            // Keep the relief and friction point established by the ankle.
            // A second correction is useful only if the actual pad still
            // hangs farther from its load-bearing face than that allowance.
            if(Toes[k].Seated) {
                if(Advance*Scale+.31<=SoleRelief) return;
                const V SoleOut=Pads[k].Joint.GetRotation().RotateVector(Up);
                if((SoleOut^Out).Size()*(.154*Scale)<=.31) {
                    // A curled toe need not reach down if a different
                    // part of this same sole already takes the load.
                    for(int i:D.Soles[k]) {
                        const double Gap=((Pose[i]-Seat)|Out)*Scale+.31;
                        if(Gap>=0.&&Gap<=SoleRelief) return;
                    }
                }
            }
            const V Stroke=Toes[k].Seated?-Out*Advance:Seat-Start;
            const double Width=FMath::Max(.16,3.*Stroke.Size());
            auto Settle=[&](int j) {
                const double Weight=1.-FMath::SmoothStep(.0,Width,V::Dist(Pose[j],Start));
                const double Allowed=FMath::Max(.0,((Pose[j]-Seat)|Out)/Advance);
                Pose[j]+=Stroke*FMath::Min(Weight,Allowed);
            };
            for(int j:D.Soles[k]) Settle(j);
            for(const auto& Fibre:D.Calves[k]) if(D.P[Fibre.Vertex].Z>=.18) Settle(Fibre.Vertex);
        };
        if(Mobile) {
            for(auto& Foot:Plants) {
                const int k=Foot.Index-6;
                if(k<0||k>=4||!Toes[k].Seated||Toes[k].Embedded) continue;
                constexpr double SeatRoom=.029;
                // A round support can peak between two toes. Keep the
                // ankle still and settle the nearest material along its
                // own surface normal, within the same compression budget.
                if(const auto* Ball=Cast<USphereComponent>(Foot.Floor.Get())) {
                    const V Middle=Frame.InverseTransformPosition(Ball->GetComponentLocation());
                    const double BallSize=Ball->GetScaledSphereRadius()/Scale;
                    double ClosestSq=FMath::Square(BallSize+SeatRoom);
                    int Tip=INDEX_NONE;
                    for(int j:D.Soles[k]) {
                        const double SpanSq=V::DistSquared(Pose[j],Middle);
                        if(SpanSq<ClosestSq) { Tip=j;ClosestSq=SpanSq; }
                    }
                    if(Tip!=INDEX_NONE&&ClosestSq>=BallSize*BallSize) {
                        const V Surface=Frame.TransformVectorNoScale((Pose[Tip]-Middle).GetSafeNormal());
                        if(Surface.Z>.54&&(Surface|Foot.Normal)>.54) {
                            Foot.Point=Ball->GetComponentLocation()+Surface*Ball->GetScaledSphereRadius();
                            Foot.Normal=Surface;
                        }
                    }
                }
                SeatSole(k,Foot.Point,Foot.Normal,SeatRoom);
            }
            // A yielding tread intercepts part of a free stroke without
            // becoming a foothold. Its travel is limited by that stroke.
            for(int k=0;k<Pressed.Num();++k) {
                const auto& Hit=Pressed[k];
                if(Hit.Blocked<=0.||Toes[k].Seated||Toes[k].Embedded) continue;
                SeatSole(k,Hit.Contact,Hit.Bearing,FMath::Min(.115,Hit.Blocked/Scale));
            }
        }
        // A toe behind the trim and the chest above it can each be
        // outside, yet leave a strip of skin through the edge. For those
        // two-sided contacts keep each whole face on a common tangent.
        // Work after pressure recovery, before testing which toes can pull.
        const double FoldBegin=Street.Stress?FPlatformTime::Seconds():0.;
        if(!FoldSupports.IsEmpty()) {
            TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_FoldContact);
            const auto& Faces=Tendon->IsVisible()?D.Extended:D.Index;
            // Each weld may have several UVs. Moving one copy of the
            // skin must move the corresponding corners on the next face.
            FBox MovedFrom(ForceInit);
            // The first pass may visit a corner through several triangles,
            // UV copies or members of the same casting. They pull on one
            // patch. Keep the net stroke in world cm across all tangents.
            TMap<int32,V> DrawByWeld;
            auto MoveWeld=[&](int Id,V Offset) {
                const FIntPoint Range=D.Fan[Id];
                const V Target=Pose[Id]+Offset;
                for(int n=Range.X;n<Range.Y;++n) {
                    const int Face=D.Adjacent[n]*3;
                    for(int t=0;t<3;++t) {
                        const int Other=D.Index[Face+t];
                        if(D.Fan[Other]!=Range) continue;
                        const double Extra=(Target-Pose[Other])|Offset;
                        if(Extra>0.) {
                            MovedFrom+=Pose[Other];
                            Pose[Other]+=Offset*FMath::Min(1.,Extra/Offset.SizeSquared());
                        }
                    }
                }
            };
            // Neighbouring triangles in the atlas travel together.
            // Refit small bounds once per pass in the posed frame.
            constexpr int GroupSize=FScan::FoldBatch;
            TArray<FBox,TInlineAllocator<128>> Groups[4];
            // A free fold may clear a thin rail at both endpoints
            // while its inner surface crosses the near edge in transit.
            // Retain the previous printed vertices for its first slide.
            const auto* OldSkin=PriorFrame?Hide->GetProcMeshSection(0):nullptr;
            const int Common=OldSkin&&OldSkin->ProcVertexBuffer.Num()==Pose.Num()?
                FMath::Min(Faces.Num(),OldSkin->ProcIndexBuffer.Num()):0;
            const auto PriorToSkin=Common?PriorFrame->GetRelativeTransform(Frame):FTransform::Identity;
            auto OldPoint=[&](int Id) {return FPrint::Position(History,OldSkin->ProcVertexBuffer,Id);};
            for(int Pass=0;Pass<8;++Pass) {
                MovedFrom.Init();
                bool Changed=false;
                for(int k=0;k<4;++k) {
                    if(Severed&(1<<k)) continue;
                    const auto& Limb=D.LimbFaces[k];
                    Groups[k].Reset();
                    const int PriorCount=!Pass&&!Toes[k].Seated?Common:0;
                    for(int i=0;i<Limb.Num();i+=GroupSize) {
                        FBox Bounds(ForceInit);
                        D.FoldCorners(k,i,Faces.Num(),PriorCount,[&](int Id,bool Earlier) {
                            Bounds+=Pose[Id];
                            if(Earlier) Bounds+=PriorToSkin.TransformPosition(OldPoint(Id));
                        });
                        Groups[k].Add(Bounds);
                    }
                }
                for(auto* Rigid:FoldSupports) {
                    const bool Moving=Rigid->IsInstanceSimulatingPhysics();
                    const auto* Carrier=Moving&&Common?
                        Street.RigidReceivers.Find(Rigid->OwnerComponent.Get()):nullptr;
                    const bool Continuous=Carrier&&Carrier->Continuous&&Carrier->Step==Street.Frame;
                    // A detached plate can be at rest while a free foot is
                    // still unwinding around it. Preserve its incoming side
                    // from the first fold, before the ankle can tow a toe
                    // through to the opposite face.
                    const bool StillMember=Continuous&&!PriorFold.IsEmpty()&&Carrier->Start.Equals(Carrier->End);
                    // A fixed fixture can catch the same free heel as a resting
                    // plate. Only known mounts without a motion track qualify.
                    const bool FixedMember=!Moving&&Common&&!PriorFold.IsEmpty()&&
                        MountedHull(Street.Parts.Find(Rigid->OwnerComponent.Get()))&&
                        !Street.RigidReceivers.Contains(Rigid->OwnerComponent.Get());
                    const bool Carried=StillMember||(Continuous&&Crushed);
                    TOptional<FLimbMotion> Plate;
                    if(Carried&&!StillMember&&!PriorFold.IsEmpty()) Plate.Emplace(Carrier->Start,Carrier->End);
                    const bool Slide=!Pass&&Common&&(!Moving||Carried);
                    int FoldMember=INDEX_NONE;
                    VisitContactHulls(*Rigid,[&](const auto& Hull,const FTransform& BodyFrame,const FBox& Box) {
                        ++FoldMember;
                        const FTransform ToHull=Frame.GetRelativeTransform(BodyFrame);
                        const FBox LocalBox=Box.TransformBy(ToHull.Inverse());
                        const FMatrix FoldBasis=ToHull.ToMatrixWithScale();
                        const V ChestPoint=ToHull.TransformPosition(Center);
                        Chaos::FVec3 ChestNormal;
                        const double Chest=Hull.PhiWithNormal(ChestPoint,ChestNormal);
                        for(int k=0;k<4;++k) {
                            if(Severed&(1<<k)) continue;
                            const V Heel=ToHull.TransformPosition(Toes[k].Local);
                            Chaos::FVec3 PadNormal;
                            const double Pad=Hull.PhiWithNormal(Heel,PadNormal);
                            // A thin member can lie right across a calf.
                            // The two broad sides cannot clear the fold
                            // joining them. Route that strip around the
                            // nearest free edge of this individual piece.
                            V Rim=V::ZeroVector;
                            double RimHeight=0.;
                            if(FSkinPlane::AcrossRim(PadNormal,ChestNormal)) {
                                const V Across=(PadNormal-ChestNormal).GetSafeNormal();
                                const double Inner=(Heel|Across)-Pad;
                                const double Outer=(ChestPoint|Across)+Chest;
                                const double Run=(Heel-ChestPoint)|Across;
                                const double T=FMath::Clamp((((Inner+Outer)*.5)-(ChestPoint|Across))/FMath::Max(.01,Run),.0,1.);
                                const V CrossAt=FMath::Lerp(ChestPoint,Heel,T);
                                double Nearest=DBL_MAX;
                                for(int d=0;d<3;++d) {
                                    if(FMath::Abs(Across[d])>.72) continue;
                                    for(double Side:{-1.,1.}) {
                                        const double End=Side>0.?Box.Max[d]:Box.Min[d];
                                        const double Distance=(End-CrossAt[d])*Side;
                                        if(Distance>=Nearest) continue;
                                        Nearest=Distance;
                                        Rim=V::ZeroVector;Rim[d]=Side;RimHeight=End*Side;
                                    }
                                }
                            }
                            // A free limb has no anchor on the far side of the
                            // member. All connected faces crossing it must roll
                            // round the same edge. Select one separating plane
                            // along the line from shoulder to ankle on demand.
                            const bool FollowRim=Toes[k].Seated||(!Toes[k].Embedded&&!Rim.IsZero()&&
                                ClearHooks.ContainsByPredicate([&](const FClearHook& Hook) {
                                    return Hook.Body==Rigid&&Hook.Member==FoldMember&&Hook.Leg==k;
                                }));
                            V SideAxis=V::ZeroVector;
                            double SidePlane=0.;
                            bool Rolled=false;
                            bool RoundSeat=false;
                            V LoadSite=V::ZeroVector;
                            auto GuideFold=[&]() {
                                if(!SideAxis.IsZero()) return;
                                // Two links can clear many tangents on a
                                // sphere. Keep the one under the loaded toe
                                // when it also clears both joints.
                                if(Toes[k].Seated&&Cast<USphereComponent>(Rigid->OwnerComponent.Get()))
                                    for(const auto& Leg:Plants) if(Leg.Index==k+6&&Leg.Floor==Rigid->OwnerComponent) {
                                        LoadSite=BodyFrame.InverseTransformPosition(Leg.Point);
                                        Chaos::FVec3 LoadAxis;
                                        const double Gap=Hull.PhiWithNormal(LoadSite,LoadAxis);
                                        const double Plane=(LoadSite|LoadAxis)-Gap;
                                        if(FMath::Min(Heel|LoadAxis,ChestPoint|LoadAxis)>=Plane) {
                                            SideAxis=LoadAxis;
                                            SidePlane=Plane;
                                            RoundSeat=true;
                                            return;
                                        }
                                    }
                                GuideCalf(Hull,ChestPoint,ChestNormal,Chest,Heel,SideAxis,SidePlane);
                            };
                            const auto& Limb=D.LimbFaces[k];
                            // Carry the pressure across the fold in one
                            // step. Moving only the three corners transfers
                            // penetration to the next face at every sweep.
                            auto RollFold=[&](FSkinPlane SeatPlane) {
                                const double Feather=.42*Scale;
                                const FBox Around=Box.ExpandBy(Feather).TransformBy(ToHull.Inverse());
                                TBitArray<> Moved(false,Pose.Num());
                                for(int Block=0;Block<Groups[k].Num();++Block) {
                                    if(!Groups[k][Block].Intersect(Around)) continue;
                                    const int Stop=FMath::Min((Block+1)*GroupSize,Limb.Num());
                                    for(int m=Block*GroupSize;m<Stop;++m) {
                                        if(Limb[m]>=Faces.Num()) break;
                                        for(int t=0;t<3;++t) {
                                            const int Id=Faces[Limb[m]+t];
                                            if(Moved[Id]) continue;
                                            Moved[Id]=true;
                                            if(D.PadInfluence(Id,Crushed&&Toes[k].Seated)<=0.) continue;
                                            const V P=ToHull.TransformPosition(Pose[Id]);
                                            // Spread only the displacement both supporting
                                            // tangents require. A clear neighbouring fold
                                            // must not be dragged back through the corner.
                                            const bool Nearer=SeatPlane.Height-(P|SeatPlane.Normal)<SidePlane-(P|SideAxis);
                                            const V PressAxis=Nearer?SeatPlane.Normal:SideAxis;
                                            const double Push=(Nearer?SeatPlane.Height:SidePlane)-(P|PressAxis);
                                            if(Push<=0.||(FollowRim&&Push>.49*Scale)) continue;
                                            const V Touch=P+PressAxis*Push;
                                            const double Share=FSkinPlane::FoldShare(Box,P,Touch,.11*Scale,Feather);
                                            const V Travel=FSkinPlane::FoldTravel(Hull,Box,P,PressAxis,Share*(Push+.08));
                                            if(Travel.IsZero()) continue;
                                            V SharedMove=ToHull.InverseTransformVector(Travel);
                                            // Pressure shared by neighbouring folds is a
                                            // soft drive. It cannot spend a second stroke
                                            // or pull a released digit through the member.
                                            // Directly embedded faces still separate below.
                                            if(Crushed&&!Toes[k].Seated&&!Toes[k].Embedded&&!PriorFold.IsEmpty()) {
                                                const V Start=Pose[Id]-Center;
                                                SharedMove=SlideFibre(Start,SharedMove,k,Id)-Start;
                                            }
                                            if(!SharedMove.IsNearlyZero(1.e-10)) MoveWeld(Id,SharedMove);
                                        }
                                    }
                                }
                            };
                            // A long diagonal can overlap the whole limb in
                            // skin space. Test the inverse separation in the
                            // receiver frame. A weld moved since the refit
                            // invalidates every group containing its old site.
                            auto FoldClear=[&](const FBox& CellBounds) {
                                if(!CellBounds.IsValid||(MovedFrom.IsValid&&CellBounds.Intersect(MovedFrom))) return false;
                                const FBox SlabBounds=CellBounds.TransformBy(FoldBasis).ExpandBy(.002);
                                if(!SlabBounds.Intersect(Box)) return true;
                                // The toe and chest planes apply only to the
                                // current pose. Preserve every incoming sweep.
                                if(Slide&&!Toes[k].Seated) return false;
                                const V Mid=SlabBounds.GetCenter(),Half=SlabBounds.GetExtent();
                                auto Above=[&](V At,V Axis,double Gap) {
                                    return Gap+((Mid-At)|Axis)>(Half|Axis.GetAbs())+.002;
                                };
                                return Above(ChestPoint,ChestNormal,Chest)||Above(Heel,PadNormal,Pad);
                            };
                            for(int Group=0;Group<Groups[k].Num();++Group) {
                                if(!Groups[k][Group].Intersect(LocalBox)) continue;
                                if(FoldClear(Groups[k][Group])) continue;
                                const int End=FMath::Min((Group+1)*GroupSize,Limb.Num());
                                for(int n=Group*GroupSize;n<End;++n) {
                                    const int Face=Limb[n];
                                    if(Face>=Faces.Num()) break;
                                    V Points[3];
                                    for(int j=0;j<3;++j) Points[j]=ToHull.TransformPosition(Pose[Faces[Face+j]]);
                                    if(Slide&&Face<Common&&!Toes[k].Seated) {
                                        // Test both ends in the member's own frame. A loose
                                        // panel can still separate two sides of the heel
                                        // after it comes to rest. The last sweep resolves
                                        // rotation and any motion outside this local fold.
                                        V Old[3];
                                        for(int j=0;j<3;++j) {
                                            const V Site=OldPoint(Faces[Face+j]);
                                            Old[j]=Carried?Carrier->Start.InverseTransformPosition(PriorFrame->TransformPosition(Site)):
                                                ToHull.TransformPosition(PriorToSkin.TransformPosition(Site));
                                        }
                                        FSkinPlane Wall;
                                        if(HoldSkinPatch(Hull,Box,Old,Points,Wall)) {
                                            // Retain the tangent of the approach. Let a
                                            // larger wrap use the full fold solve below.
                                            for(int j=0;j<3;++j) {
                                                const double Push=Wall.Height-(Points[j]|Wall.Normal);
                                                if(Push<=.001) continue;
                                                const int Id=Faces[Face+j];
                                                V& Spent=DrawByWeld.FindOrAdd(D.Fan[Id].X,V::ZeroVector);
                                                const V Axis=BodyFrame.TransformVectorNoScale(Wall.Normal);
                                                const double Advance=FLimbMotion::WireTravel(Spent,Axis,.11*Scale,Push);
                                                if(Advance<=0.) continue;
                                                Spent+=Axis*Advance;
                                                const V Shift=Wall.Normal*Advance;
                                                MoveWeld(Id,ToHull.InverseTransformVector(Shift));
                                                Points[j]+=Shift;
                                                Changed=true;
                                            }
                                        }
                                    }
                                    const V A=Points[0],B=Points[1],C=Points[2];
                                    if(!Box.Intersect(FBox(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C)))) continue;
                                    auto Clear=[&](V At,V Out,double Distance) {
                                        return Distance+FMath::Min3((A-At)|Out,(B-At)|Out,(C-At)|Out)>=0.;
                                    };
                                    if(Clear(ChestPoint,ChestNormal,Chest)||Clear(Heel,PadNormal,Pad)) continue;
                                    // A tangent at any point separates the entire
                                    // hull. Find the least intrusive one for this
                                    // face, testing the limiting corner next.
                                    V Out=V::ZeroVector;
                                    // The side of a thin member facing away from
                                    // both joints can be nearer to an embedded
                                    // face. Pushing different triangles towards
                                    // opposite sides threads the skin through it.
                                    // Seed with the two anatomical support planes.
                                    auto Test=[&](V Axis,double Height) {
                                        return FMath::Min3(A|Axis,B|Axis,C|Axis)-Height;
                                    };
                                    Out=ChestNormal;
                                    double PlaneHeight=(ChestPoint|Out)-Chest;
                                    double Best=Test(Out,PlaneHeight);
                                    // A zero-weight vertex can share a face with
                                    // the thigh. Keep testing that triangle, but
                                    // let the chest seat it on the near face
                                    // instead of dragging it round a distant heel.
                                    // Once contact has displaced the ankle, the heel
                                    // cannot guide a later pass around the far rim.
                                    // Keep the entire fold on its chest support.
                                    const V* AnkleFold=FoldBearing(D,Face,Toes[k].Embedded,Heel);
                                    const double PadHeight=(Heel|PadNormal)-Pad;
                                    const double HeelSlack=Test(PadNormal,PadHeight);
                                    if(AnkleFold&&HeelSlack>Best) {
                                        Best=HeelSlack;Out=PadNormal;PlaneHeight=PadHeight;
                                    }
                                    FSkinPlane FoldSeat{Out,PlaneHeight};
                                    Best=FoldSeat.SeatFold(Hull,Box,Points,ChestPoint,
                                        AnkleFold,Best);
                                    Out=FoldSeat.Normal;
                                    PlaneHeight=FoldSeat.Height;
                                    if(Best>=-.04) continue;
                                    if((!Moving||StillMember)&&Face<Common&&!Box.IsInside(A)&&!Box.IsInside(B)&&!Box.IsInside(C)) {
                                        V Old[3];
                                        for(int j=0;j<3;++j) Old[j]=ToHull.TransformPosition(PriorToSkin.TransformPosition(
                                            OldPoint(Faces[Face+j])));
                                        if(FSkinPlane::ClearsRim(Box,Old,Points)) continue;
                                    }
                                    // Separate the few affected faces first.
                                    // If the fold still crosses the member,
                                    // spread the correction to its neighbours.
                                    // A loaded heel can wrap around a rung
                                    // but must keep its tread on the far side.
                                    const bool Wrap=!Rim.IsZero()&&FSkinPlane{Rim,RimHeight}.NeedsRim(
                                        Points,{Out,PlaneHeight},Box,.49*Scale);
                                    // The ankle and chest can clear a slanted
                                    // support together even when its bounding
                                    // box separates them. Find a common face
                                    // of the cooked shape before trying the rim.
                                    if(AnkleFold&&SideAxis.IsZero()) GuideFold();
                                    const double PadRoom=(Heel|SideAxis)-SidePlane;
                                    const bool Shared=PadRoom>=.0;
                                    if(AnkleFold&&(Shared||!FollowRim||Wrap)) {
                                        if(!Shared&&FollowRim) {SideAxis=Rim;SidePlane=RimHeight;}
                                        // A plane with the most room for the line between
                                        // the two joints may cut far into the calf. Keep
                                        // both joints clear on the nearer tangent when
                                        // it takes less travel to free this entire face.
                                        FSkinPlane SeatPlane{SideAxis,SidePlane};
                                        if(Shared&&Best>Test(SideAxis,SidePlane)) {
                                            const auto NearFace=SeatPlane.RollToward({Out,PlaneHeight},ChestPoint,Heel);
                                            if((!RoundSeat||(LoadSite|NearFace.Normal)>=NearFace.Height)&&
                                               Test(NearFace.Normal,NearFace.Height)>Test(SideAxis,SidePlane))
                                                SeatPlane=NearFace;
                                        }
                                        // Spread the bend while finding its path
                                        // around the edge. Finish on individual
                                        // faces so the feathered margin cannot
                                        // keep displacing a neighbouring fold.
                                        if(Pass>0&&Pass<4&&!Rolled) {
                                            RollFold(SeatPlane);
                                            Changed=Rolled=true;
                                        }
                                        if((StillMember||FixedMember||Plate.IsSet())&&!Toes[k].Seated&&Face<Common)
                                            SeatPlane=GuidePrint(Hull,Box,SeatPlane,Faces.GetData()+Face,Pose,PriorFold,
                                                PriorToSkin,ToHull,ReleasedPadStroke,Plate?&Plate.GetValue():nullptr,History);
                                        Out=SeatPlane.Normal;
                                        PlaneHeight=SeatPlane.Height;
                                    }
                                    for(int j=0;j<3;++j) {
                                        const V Now=ToHull.TransformPosition(Pose[Faces[Face+j]]);
                                        const double Sink=PlaneHeight-(Now|Out);
                                        if(Sink<=0.) continue;
                                        if(Street.ControlRun&&Pass==7&&Sink>.25&&this==&Street.Player&&j==0)
                                            UE_LOG(LogTemp,Display,TEXT("Fold contact %d leg %d face %d push %.2f axis %s chest %s heel %s box %s"),
                                                Street.Frame-48,k,Face/3,Sink,*Out.ToCompactString(),*ChestPoint.ToCompactString(),*Heel.ToCompactString(),*Box.GetCenter().ToCompactString());
                                        MoveWeld(Faces[Face+j],ToHull.InverseTransformVector(Out*(Sink+.08)));
                                        Changed=true;
                                    }
                                }
                            }
                        }
                    });
                }
                if(!Changed) break;
            }
        }
        if(Street.Stress) Street.Cost.FoldContact+=FPlatformTime::Seconds()-FoldBegin;
        // A welded socket belongs to the mantle. The leg solver can
        // move the next ring, but cannot pull this one off the body.
        // Another creature's core can enter the opening even when it
        // misses the surrounding triangles. Compress the collar with
        // its shared rim before posing the arm from that socket.
        if(!UsesPads()) for(auto* Other:{Street.Player.Body,Street.Rival.Body,Street.Scout.Body}) {
            if(!Other||Other==Body||!Other->IsPhysicsCollisionEnabled()) continue;
            const V Core=Frame.InverseTransformPosition(Other->GetComponentLocation());
            const double Width=(Other->GetScaledSphereRadius()+.65)/Scale;
            if(V::DistSquared(Core,Center)>FMath::Square(ContactRadius/Scale+Width)) continue;
            for(int k=1;k<D.Rims.Num();++k) {
                const auto& Rim=D.Rims[k];
                FBox Bounds(ForceInit);
                for(int Id:Rim) Bounds+=Pose[Id];
                if(Bounds.ComputeSquaredDistanceToPoint(Core)>Width*Width) continue;
                V Near=Bounds.GetClosestPointTo(Core);
                const V Out=(Near-Core).GetSafeNormal(1.e-9,(Center-Core).GetSafeNormal());
                for(const auto& P:D.Insertions[k].Collar)
                    Pose[P.Vertex]+=Out*(FMath::Max(.0,Width-((Pose[P.Vertex]-Core)|Out))*P.Influence);
                for(int Id:Rim) Pose[Id]+=Out*FMath::Max(.0,Width-((Pose[Id]-Core)|Out));
            }
        }
        // Two corners can clear opposite sides of a hook. Check the
        // surface of the fold between them on the actual pressure surface,
        // before accepting foot loads or computing the reflecting normals.
        const double SteelBegin=Street.Stress?FPlatformTime::Seconds():0.;
        TArray<FMantleWire,TInlineAllocator<4>> Wires;
        TArray<V> Earlier,Uncaught;
        const double CableDraw=.21*(Street.Tune.FibreStretch-1.);
        int PriorCorners=0;
        if(PriorFrame&&!Street.MovingWires.IsEmpty()) {
            const auto* Last=Hide->GetProcMeshSection(0);
            if(Last&&Last->ProcVertexBuffer.Num()==Pose.Num()&&Last->SectionLocalBox.IsValid) {
                const FTransform PreviousSkin=PriorFrame->GetRelativeTransform(Frame);
                FBox Range=Last->SectionLocalBox.TransformBy(PreviousSkin)+FBox(Pose.GetData(),Pose.Num());
                if(History) Range+=History->Bounds.TransformBy(PreviousSkin);
                for(const auto& Lead:Street.MovingWires) {
                    const auto* Track=Street.RigidReceivers.Find(Lead);
                    if(!Lead.IsValid()||!Track||Track->Step!=Street.Frame) continue;
                    const FMantleWire Wire(Lead.Get(),*Track,Frame,Scale);
                    const FBox Stroke=Wire.Travel();
                    if(!Stroke.Intersect(Range)||!Wire.MayReach(Range)) continue;
                    const V Mid=Wire.Path.End.GetLocation();
                    const V Axis=Wire.Path.End.GetRotation().GetAxisZ()*Wire.Half;
                    Shafts.Add({Mid-Axis,Mid+Axis,Stroke,Wire.Radius,Wires.Add(Wire)});
                }
                if(!Wires.IsEmpty()) {
                    Uncaught=Pose;
                    PriorCorners=Last->ProcIndexBuffer.Num();
                    FMantleWire::ReadSkin(Earlier,*this,*Last,PreviousSkin);
                }
            }
        }
        if(!Shafts.IsEmpty()) {
            TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_SteelFold);
            const auto& Faces=Tendon->IsVisible()?D.Extended:D.Index;
            const double Margin=.009;
            // The six shoulder openings have no cap triangles. A severed
            // cable can pass down the opening without touching a torso
            // face and leave the first row of the leg threaded on it.
            // Keep the entire weld on the entry side before skinning.
            for(int k=1;k<D.Rims.Num();++k) {
                const auto& Rim=D.Rims[k];
                FBox Bounds(ForceInit);
                for(int Id:Rim) Bounds+=Pose[Id];
                for(const auto& Rod:Shafts) {
                    if(Rod.Wire>=0) continue; // the current shaft already seats the rim
                    if(!Bounds.ExpandBy(.08).Intersect(Rod.Box)) continue;
                    const V Seat=FMath::ClosestPointOnSegment(Center,Rod.A,Rod.B);
                    const V Out=(Center-Seat).GetSafeNormal();
                    const double Gap=Rod.Radius+.65/Scale;
                    for(const auto& P:D.Insertions[k].Collar) {
                        const V Here=Pose[P.Vertex];
                        Pose[P.Vertex]+=Out*(FMath::Max(.0,Gap-((Here-Seat)|Out))*P.Influence);
                    }
                    for(int Id:Rim)
                        Pose[Id]+=Out*FMath::Max(.0,Gap-((Pose[Id]-Seat)|Out));
                }
            }
            constexpr int CornersPerBatch=FScan::SweepBatch;
            const int PriorVisible=FMath::Min(Faces.Num(),PriorCorners);
            constexpr int RestGroup=32;
            TArray<FBox> RestBounds;
            TArray<uint8> Cleared;
            Cleared.SetNumZeroed(FMath::DivideAndRoundUp(Faces.Num(),CornersPerBatch));
            const bool VerifySteel=Street.Stress&&Street.Frame%15==0;
            int Folds=0;
            // A correction across a hook also moves the adjacent
            // triangles. Rebuild the bounds of changed tissue before
            // accepting the fold, including faces visited earlier.
            for(int Pass=0;Pass<6;Pass++) {
                const int PreviousFolds=Folds;
                for(int Start=0;Start<Faces.Num();Start+=CornersPerBatch) {
                    // This pass sees the same fixed rods. Repeat a clean
                    // triangle group only if a later correction moved
                    // one of its corners, including welded UV copies.
                    const int RegionId=Start/CornersPerBatch;
                    if(Cleared[RegionId]&&!VerifySteel) continue;
                    const int EnteredAt=Folds;
                    const int End=FMath::Min(Start+CornersPerBatch,Faces.Num());
                    // Refit once per distinct corner of this batch. The current
                    // and previous meshes may include different shoulder caps.
                    FBox Bounds(ForceInit);
                    for(int Id:D.StrokeCorners(Start,Faces.Num())) Bounds+=Pose[Id];
                    if(Start<PriorVisible)
                        for(int Id:D.StrokeCorners(Start,PriorVisible)) Bounds+=Earlier[Id];
                    if(VerifySteel) {
                        FBox FullBounds(ForceInit);
                        for(int i=Start;i<End;i++) FullBounds+=Pose[Faces[i]];
                        for(int i=Start;i<FMath::Min(End,PriorCorners);i++) FullBounds+=Earlier[Faces[i]];
                        checkf(Bounds.Min==FullBounds.Min&&Bounds.Max==FullBounds.Max,
                            TEXT("A steel sweep lost a current or previous skin corner"));
                    }
                    for(const auto& Rod:Shafts) {
                        if(!Bounds.Intersect(Rod.Box)) continue;
                        if(Rod.Wire>=0&&!Wires[Rod.Wire].MayReach(Bounds)) continue;
                        for(int i=Start;i<End;i+=3) {
                            const V A=Pose[Faces[i]],B=Pose[Faces[i+1]],C=Pose[Faces[i+2]];
                            const FBox Face(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C));
                            double Gap;
                            V Seat,Out;
                            if(Rod.Wire>=0) {
                                if(i+2>=PriorCorners) continue;
                                const V From[3]={Earlier[Faces[i]],Earlier[Faces[i+1]],Earlier[Faces[i+2]]};
                                auto& Wire=Wires[Rod.Wire];
                                const FBox Arc=Face+FBox(From,3);
                                if(!Arc.Intersect(Rod.Box)||!Wire.MayReach(Arc)) continue;
                                const V To[3]={A,B,C};
                                const V Backing=JacketCore(*this,D,Faces.GetData()+i,Center,Rod.A,Rod.B,Rod.Radius);
                                if(!Wire.Press(From,To,Backing,Out,Gap,Pass==0)) continue;
                                Seat=Wire.Path.End.GetLocation();
                            } else {
                                if(!Face.Intersect(Rod.Box)) continue;
                                V Point;
                                if(!FSteelContact::Touches(Rod.A,Rod.B,Rod.Radius,A,B,C,Point)) continue;
                                Gap=Rod.Radius+.55/Scale;
                                const V Backing=Rod.PadSide?JacketCore(*this,D,Faces.GetData()+i,Center,Rod.A,Rod.B,Rod.Radius):Center;
                                FSteelContact::SeatFace(Rod.A,Rod.B,Backing,Point,A,B,C,Gap,Seat,Out);
                            }
                            checkf(!Cleared[RegionId],TEXT("An unchanged steel contact region acquired a new hit"));
                            // Move the whole triangle to one side. Feather the
                            // correction into its neighbours in the unposed
                            // anatomy so a separate fold can slide past it.
                            const V OriginOfFold=(D.P[Faces[i]]+D.P[Faces[i+1]]+D.P[Faces[i+2]])/3.;
                            const double Reach=FMath::Max3(V::Dist(OriginOfFold,D.P[Faces[i]]),
                                V::Dist(OriginOfFold,D.P[Faces[i+1]]),V::Dist(OriginOfFold,D.P[Faces[i+2]]));
                            // Pressure spreads in the fixed anatomical
                            // frame. Build its bounds once on first use
                            // and keep the original vertex update order.
                            if(RestBounds.IsEmpty()) {
                                RestBounds.Reserve(FMath::DivideAndRoundUp(D.P.Num(),RestGroup));
                                for(int j=0;j<D.P.Num();j+=RestGroup) {
                                    FBox Chunk(ForceInit);
                                    const int Stop=FMath::Min(j+RestGroup,D.P.Num());
                                    for(int m=j;m<Stop;++m) Chunk+=D.P[m];
                                    RestBounds.Add(Chunk);
                                }
                            }
                            const double InfluenceSq=FMath::Square(Reach+.145);
                            for(int Chunk=0;Chunk<RestBounds.Num();++Chunk) {
                                const int First=Chunk*RestGroup;
                                const int Stop=FMath::Min(First+RestGroup,Pose.Num());
                                if(RestBounds[Chunk].ComputeSquaredDistanceToPoint(OriginOfFold)>InfluenceSq+1.e-12) {
                                    if(VerifySteel) for(int j=First;j<Stop;++j)
                                        checkf(V::DistSquared(OriginOfFold,D.P[j])>=InfluenceSq,
                                            TEXT("Steel pressure missed an active fibre"));
                                    continue;
                                }
                                for(int j=First;j<Stop;++j) {
                                    const double R2=V::DistSquared(OriginOfFold,D.P[j]);
                                    if(R2>=InfluenceSq) continue;
                                    const double Sink=Gap-((Pose[j]-Seat)|Out);
                                    if(Sink<=-Margin) continue;
                                    const double Share=1.-FMath::SmoothStep(Reach,Reach+.145,FMath::Sqrt(R2));
                                    double Raise=Share*FSteelContact::Press(Sink,Margin);
                                    if(Rod.Wire>=0) {
                                        // Once the outer layer runs out of draw, the lead
                                        // slips. Preserve independent pressure from steel.
                                        Raise=FLimbMotion::WireTravel(Pose[j]-Uncaught[j],Out,CableDraw,Raise);
                                        if(Raise<=0.) continue;
                                    }
                                    Pose[j]+=Out*Raise;
                                    // The cap occupies a suffix of the
                                    // same face order when the arm closes.
                                    const FIntPoint Ring=D.Fan[j];
                                    for(int m=Ring.X;m<Ring.Y;++m) {
                                        const int Adj=3*D.Adjacent[m];
                                        if(Adj<Faces.Num()) Cleared[Adj/CornersPerBatch]=0;
                                    }
                                }
                            }
                            ++Folds;
                        }
                    }
                    if(Folds==EnteredAt) Cleared[RegionId]=1;
                }
                if(Folds==PreviousFolds) break;
            }
            if(SkinStep!=INDEX_NONE&&SkinStep+1==Street.Frame)
                for(const auto& Lead:Wires) Lead.Kick(*this,Frame,Dt,Street.TitanRun&&this==&Street.Player?Street.Frame-48:INDEX_NONE);
            if(Folds&&Street.Review)
                UE_LOG(LogTemp,Display,TEXT("Steel fold %.3f faces %d"),Street.Time,Folds);
        }
        PawStage(TEXT("seat"));
        // Receiver motion spans two consecutive world steps. A new
        // skin, a pose refit in the same step or a skipped simulation
        // has no matching prior stroke. Retain the current pressure fit.
        const double HideBegin=Street.Stress?FPlatformTime::Seconds():0.;
        if(Street.Stress) Street.Cost.SteelFold+=HideBegin-SteelBegin;
        if(PriorFrame&&SkinStep!=INDEX_NONE&&SkinStep+1==Street.Frame)
            SlideHide(Street,D,*PriorFrame,FreeSurface);
        if(Street.Stress) Street.Cost.HideSlide+=FPlatformTime::Seconds()-HideBegin;
        PawStage(TEXT("slide"));
        SkinIntake=IntakePose;
        SkinStep=Street.Frame;
        if(MeasureBrace) {
            double Front=-DBL_MAX;
            int Near=0;
            for(const V& At:Pose) {
                const double Reach=PatchDepth(At);
                Front=FMath::Max(Front,Reach);
                Near+=Reach>=-3./Scale;
            }
            if(Front> -DBL_MAX&&BeforeBrace> -DBL_MAX)
                UE_LOG(LogTemp,Display,TEXT("Shoulder bearing %.2f drive %.3f reach cm %.2f to %.2f near %d draw %.3f"),
                    Street.Time,Thrust,BeforeBrace*Scale,Front*Scale,Near,Draw);
        }
        // A ray under the planned landing can reach the ground even
        // when a cross member has folded the actual foot up beside it.
        // Only a pad that reached its support may carry load, drive the
        // next stride or displace surface water.
        if(Street.ControlRun&&Mobile&&this==&Street.Player) for(int k=0;k<4;k++) {
            const auto& Paw=Street.Strand.Paws[k];
            if(!Paw.Seated||!Paw.Base.IsValid()) continue;
            const V TouchLocal=Frame.InverseTransformPosition(Paw.Point);
            double Distance=DBL_MAX;
            int Closest=INDEX_NONE;
            for(int j:D.Soles[k]) {
                const double GapSq=V::DistSquared(Pose[j],TouchLocal);
                if(GapSq<Distance) {Distance=GapSq;Closest=j;}
            }
            if(Closest!=INDEX_NONE)
                UE_LOG(LogTemp,Display,TEXT("Wall tread %d id %d skin %.2f vertex %d at %s on %s slot %d normal %s"),
                    Street.Frame-48,k,FMath::Sqrt(Distance)*Scale,Closest,*Frame.TransformPosition(Pose[Closest]).ToCompactString(),
                    *GetNameSafe(Paw.Base.Get()),Paw.Instance,*Paw.Normal.ToCompactString());
        }
        if(SkinBed.HasContacts()) for(int k=0;k<4;++k) if(!(Severed&(1<<k))) {
            SkinBed.Heel[k]=Toes[k].Local;
            SkinBed.Embedded[k]=Toes[k].Embedded;
        }
        const int Tried=SupportMask>>6;
        if(Mobile) for(int j=Plants.Num()-1;j>=0;j--) {
            auto& Plant=Plants[j];
            const int Leg=Plant.Index-6;
            if(Leg<0||Leg>=4) continue;
            auto& Pad=Pads[Leg];
            auto* Obstacle=Pad.Support.Get();
            const V LocalPoint=Frame.InverseTransformPosition(Plant.Point);
            const V LocalNormal=Frame.InverseTransformVectorNoScale(Plant.Normal);
            // The tread probe can land beyond the folded toe. Choose
            // the nearest part of the final sole on that same face.
            auto WithinTread=[&](int i) {
                return FMath::Abs((Pose[i]-LocalPoint)|LocalNormal)*Scale<=TreadGap;
            };
            if(Street.TitanRun&&this==&Street.Player) {
                double Least=DBL_MAX;
                for(int i:D.Soles[Leg]) Least=FMath::Min(Least,((Pose[i]-LocalPoint)|LocalNormal)*Scale);
                UE_LOG(LogTemp,Display,TEXT("Sole height %d leg %d low %.3f floor %s slot %d"),
                    Street.Frame-48,Leg,Least,*GetNameSafe(Obstacle),Pad.Instance);
            }
            double Distance=DBL_MAX;
            int Closest=INDEX_NONE;
            for(int i:D.Soles[Leg]) if(WithinTread(i)) {
                const double GapSq=V::DistSquared(Pose[i],LocalPoint);
                if(GapSq<Distance) {Distance=GapSq;Closest=i;}
            }
            if(Closest!=INDEX_NONE&&Obstacle) {
                auto* Rigid=Obstacle->GetBodyInstance(NAME_None,true,Pad.Instance);
                auto Touches=[&](int i,bool Retain=false) {
                    if(!Rigid) return false;
                    const V SkinPoint=Frame.TransformPosition(Pose[i]);
                    V OnSurface;
                    const double Gap=Rigid->GetDistanceToBody(SkinPoint,OnSurface);
                    if(Gap<0.||Gap>TreadGap) return false;
                    // A nearby riser is not the top the gauge found.
                    // Keep looking for a digit bearing on this tread.
                    if(Gap>KINDA_SMALL_NUMBER&&(SkinPoint.Z-OnSurface.Z<=Gap*KINDA_SMALL_NUMBER||
                        ((SkinPoint-OnSurface)|Plant.Normal)<=Gap*KINDA_SMALL_NUMBER)) return false;
                    // Inside a convex the closest point query reports
                    // zero. Recover the actual face from above the pad.
                    if(Gap<=KINDA_SMALL_NUMBER) {
                        const V Probe=SkinPoint+Plant.Normal*4.;
                        if(Rigid->GetDistanceToBody(Probe,OnSurface)<=0.) return false;
                    }
                    if(V::DistSquared(SkinPoint,OnSurface)>TreadGap*TreadGap) return false;
                    if(Retain&&!OnSurface.Equals(V::PointPlaneProject(SkinPoint,Plant.Point,Plant.Normal),.01)) return false;
                    if(Street.Review&&Crushed&&this==&Street.Player&&Street.Frame%4==0)
                        UE_LOG(LogTemp,Display,TEXT("Sole patch %.2f leg %d correction %.2f gap %.2f"),
                            Street.Time,Leg,V::Dist(Plant.Point,OnSurface),V::Dist(SkinPoint,OnSurface));
                    if(const auto* Ball=Cast<USphereComponent>(Obstacle)) {
                        const V Surface=(OnSurface-Ball->GetComponentLocation()).GetSafeNormal();
                        if(Surface.Z<=.5||(Surface|Plant.Normal)<=.54) return false;
                        Plant.Normal=Surface;
                    }
                    Plant.TreadDigit=i;
                    Plant.Point=OnSurface;
                    return true;
                };
                const int HeldTip=Plant.TreadDigit;
                if(HeldTip!=Closest&&PriorFrame&&PriorFold.IsValidIndex(HeldTip)&&WithinTread(HeldTip)&&
                   V::DistSquared(Frame.TransformPosition(Pose[HeldTip]),PriorFrame->TransformPosition(PriorPointAt(HeldTip)))<=
                       TreadGap*TreadGap&&Touches(HeldTip,true)) continue;
                if(Touches(Closest)) continue;
                // The leading toe may overhang a step. Keep a heel
                // which still reaches the support behind that edge.
                if(D.Soles[Leg].ContainsByPredicate([&](int i) {
                    return i!=Closest&&WithinTread(i)&&Touches(i);
                })) continue;
            }
            SupportMask&=~(1<<Plant.Index);
            Pad.Support.Reset();
            Plants.RemoveAt(j,1,EAllowShrinking::No);
        }
        if(Crushed&&Mobile&&Street.Review&&this==&Street.Player&&Street.Frame%4==0) {
            int Seats=0;
            for(int k=0;k<4;k++) if(Toes[k].Seated) Seats|=1<<k;
            UE_LOG(LogTemp,Display,TEXT("Tread solve %.2f candidates %d clear %d retained %d"),
                Street.Time,Tried,Seats,int(SupportMask>>6));
        }
    }
    WetHide(Street.Bursts,Dt);
    SkinBed.FreeSurface=FreeSurface;
    SkinBed.PadDraw=FScan::SeatReach(Street.Tune.FibreStretch);
    PublishSkin(D,false,&SkinBed);
}

// Touch the deformed surface once. The vertex then carries the deposit
// through every fold, without a world projection or a history of hits.
bool FCreature::CoatHide(V Centre,double Span,double Dose,double Aspect,double Limit)
{
    if(!Hide||Pose.IsEmpty()||Mass<=0.f||Span<=0.||Aspect<=0.||Dose==0.) return false;
    const auto& Frame=Hide->GetComponentTransform();
    const double Range=Span*FMath::Max(1.,Aspect)+Hide->Bounds.SphereRadius;
    if(V::DistSquared(Centre,Hide->Bounds.Origin)>Range*Range) return false;
    if(SkinFilm.Num()!=Pose.Num()) SkinFilm.Init(FVector2D::ZeroVector,Pose.Num());
    // Work in the skin frame. Stretch the powder along world up.
    const V Origin=Frame.InverseTransformPosition(Centre);
    const V Scale=Frame.GetScale3D()/Span;
    const V Vertical=Frame.InverseTransformVectorNoScale(Up);
    const double Flatten=1./(Aspect*Aspect)-1.;
    bool Changed=false;
    for(int i=0;i<Pose.Num();++i) {
        const V D=(Pose[i]-Origin)*Scale;
        const double Falloff=1.-D.SizeSquared()-Flatten*FMath::Square(D|Vertical);
        if(Falloff<=0.) continue;
        auto& Film=SkinFilm[i];
        const double Before=Film.Y;
        if(Dose<0.) {
            // A fresh splash displaces loose dust. The sheen drains
            // with the water film, leaving the dark clot in place.
            const double Cover=FMath::Min(1.,-Dose*Falloff);
            if(Cover<.5/127.) continue;
            Film.Y=FMath::Lerp(FMath::Min(.0,Before),-1.,Cover);
            Film.X=FMath::Max(Film.X,Cover);
            FilmLife=RunoffSeconds;
        } else if(Before<Limit) {
            // A wet clot stays visible. Dust can cover the dry, thin
            // edge once its deposit exceeds the blood left there.
            const double Settle=FMath::Min(1.,Dose*Falloff);
            if(Before>=0.) Film.Y=FMath::Lerp(Before,Limit,Settle);
            else if(Limit==1.&&Film.X<=0.) Film.Y+=Settle*(1.+Before);
        }
        Changed|=Before!=Film.Y;
    }
    Fouled|=Changed;
    return Changed;
}

// Sample the rendered waterline once per patch, then carry its film on
// the moving vertices. Leave the dried deposit in the second channel.
void FCreature::WetHide(TConstArrayView<FFlood> Pools,float Dt)
{
    if(Pose.IsEmpty()||(Pools.IsEmpty()&&FilmLife<=0.f)) return;
    constexpr int Steps=16,Row=Steps+1;
    FVector2D Surface[Row*Row];
    const FTransform ToWorld=Hide->GetComponentTransform();
    const FBox Bounds=FBox(Pose.GetData(),Pose.Num()).TransformBy(ToWorld);
    const V Pitch=Bounds.GetSize().ComponentMax(V::OneVector)/Steps;
    bool Reached=false;
    for(int y=0;y<Row;++y) for(int x=0;x<Row;++x) {
        const V Site=Bounds.Min+V(x*Pitch.X,y*Pitch.Y,0.);
        auto& Band=Surface[x+Row*y];
        Band=FVector2D::ZeroVector;
        for(const FFlood& Pool:Pools) {
            const int WaterIndex=Pool.CellAt(Site);
            if(!Pool.H.IsValidIndex(WaterIndex)||!Pool.Bed.IsValidIndex(WaterIndex)||Pool.H[WaterIndex]<.7f||Pool.Bed[WaterIndex]>=1499.f||
                (!Pool.Aperture.IsEmpty()&&Pool.Aperture[WaterIndex]<=0.f)) continue;
            const double Height=Pool.SurfaceZ(Site-Pool.Origin,WaterIndex);
            if(Height<=Pool.Bed[WaterIndex]||Height<Bounds.Min.Z||Pool.Bed[WaterIndex]>Bounds.Max.Z) continue;
            if(Band.X<=Band.Y||Height>Band.X) Band=FVector2D(Height,Pool.Bed[WaterIndex]);
            Reached=true;
        }
    }
    if(!Reached&&FilmLife<=0.f) return;
    if(SkinFilm.Num()!=Pose.Num()) SkinFilm.Init(FVector2D::ZeroVector,Pose.Num());
    constexpr float Seconds=RunoffSeconds;
    FilmLife=Reached?Seconds:FMath::Max(0.f,FilmLife-Dt);
    ParallelFor(TEXT("SkinRunoff"),Pose.Num(),2048,[&](int i) {
        auto& Film=SkinFilm[i];
        Film.X=FilmLife>0.f?FMath::Max(.0,Film.X-Dt/Seconds):0.;
        if(!Reached) return;
        const V At=ToWorld.TransformPosition(Pose[i]);
        const V Grid=(At-Bounds.Min)/Pitch;
        const int x=FMath::Clamp(FMath::FloorToInt(Grid.X),0,Steps-1);
        const int y=FMath::Clamp(FMath::FloorToInt(Grid.Y),0,Steps-1);
        const double U=Grid.X-x,W=Grid.Y-y;
        const int a=x+Row*y;
        const auto Near=Surface[a+int(U>=.5)+Row*int(W>=.5)];
        if(Near.X<=Near.Y) return;
        // Never bridge a dry bank or closed plate by interpolation.
        auto Wet=[&](int k) {return Surface[k].X>Surface[k].Y?Surface[k]:Near;};
        const auto Band=FMath::BiLerp(Wet(a),Wet(a+1),Wet(a+Row),Wet(a+Row+1),U,W);
        if(At.Z>=Band.Y) Film.X=FMath::Max(Film.X,FMath::SmoothStep(.0,1.5,Band.X-At.Z));
    });
}

// The last contact, pressure fit or debris pass can still unfold
// a triangle after the compliant solver. Bound the actual draw mesh
// independently of the received pose, including re-publication by
// fragments and UV copies on the other side of a seam.
void FScan::ReleaseFolds(TArray<V>& Surface,bool Open,TConstArrayView<FProcMeshVertex> Submitted,TConstArrayView<int> Changed) const
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_ReleaseFolds);
    // The lip carries the attached limb. A short stitch should draw
    // adjacent skin toward the lip instead of folding the aperture.
    TBitArray<> Lip(false,Surface.Num());
    for(int k=Open?0:1;k<Rims.Num();++k) for(int i:Rims[k]) {
        if(NextCopy[i]==INDEX_NONE) continue;
        int j=i;
        do {
            Lip[j]=true;
            j=NextCopy[j];
        } while(j!=i);
    }
    // A vertex that just took a load has much less freedom to move
    // than its unsupported neighbours. Give all copies the same
    // mobility. Retain some movement even for two opposed contacts.
    for(int i:Changed) {
        int j=i;
        do {
            Lip[j]=true;
            j=NextCopy[j];
        } while(j!=i);
    }
    // Some faces contain two different atlas indices at exactly
    // the same rest point. They have no positive-length link.
    if(Changed.IsEmpty()) for(int i=0;i<Surface.Num();++i) {
        const int Next=NextCopy[i];
        if(Next==i||Next==INDEX_NONE||Surface[i]==Surface[Next]) continue;
        for(int Copy=Next;Copy!=i;Copy=NextCopy[Copy]) Surface[Copy]=Surface[i];
    }
    TArray<int,TInlineAllocator<128>> Pending;
    auto Move=[&](int i,V At) {
        if(At==Surface[i]) return;
        int Copy=i;
        do {
            Surface[Copy]=At;
            Copy=NextCopy[Copy];
        } while(Copy!=i);
        Pending.Add(i);
    };
    auto Inspect=[&](int i,bool First) {
        for(int k=StretchOffset[i];k<StretchOffset[i+1];++k) {
            const auto& Link=StretchEdges[k];
            const int j=Link.Vertex;
            if((First&&j<i)||!(Open?Link.Open:Link.Closed)) continue;
            if(V::DistSquared(Surface[i],Surface[j])<=4.5*4.5*Link.RestSquared) continue;
            // Project along the fibre, so an oblique pull cannot kink
            // the ring as independent axis clamps would. Keep some
            // slack between the correction and activation lengths.
            V A=Surface[i],B=Surface[j];
            const V Gap=A-B;
            const double Target=4.*FMath::Sqrt(Link.RestSquared);
            const V Excess=Gap*(1.-Target/Gap.Size());
            const double Share=Lip[i]==Lip[j]?.5:Lip[i]?.02:.98;
            A-=Excess*Share;
            B+=Excess*(1.-Share);
            Move(i,A);
            Move(j,B);
        }
    };
    // Once the full skin is fitted, pressure only disturbs the
    // welded corners in the contact patch and their neighbours.
    if(!Changed.IsEmpty()) Pending.Append(Changed.GetData(),Changed.Num());
    else for(int i=0;i<Surface.Num();++i) if(NextCopy[i]!=INDEX_NONE) Inspect(i,true);
    // Revisiting every changed fan closes the boundary of the repair.
    // With fixed positive inverse masses each projection decreases
    // squared mass-weighted distance to the feasible bind pose. The
    // half-edge margin prevents a chase after sub-ulp corrections.
    while(!Pending.IsEmpty()) Inspect(Pending.Pop(EAllowShrinking::No),false);

    // A lodged fragment can press again after the limbs have been
    // drawn. Their roots are already fixed. Carry the last safe fold
    // out from each root only as far as the contact can overdraw it.
    // Each restored fan is from the same bounded mesh and stays put.
    if(Submitted.IsEmpty()) return;
    check(Submitted.Num()==Surface.Num());
    for(int i=0;i<Surface.Num();++i) if(Lip[i]) Move(i,Submitted[i].Position);
    while(!Pending.IsEmpty()) {
        const int i=Pending.Pop(EAllowShrinking::No);
        for(int k=StretchOffset[i];k<StretchOffset[i+1];++k) {
            const auto& Link=StretchEdges[k];
            const int j=Link.Vertex;
            if((Open?Link.Open:Link.Closed)&&V::DistSquared(Surface[i],Surface[j])>4.5*4.5*Link.RestSquared)
                Move(j,Submitted[j].Position);
        }
    }
}

const FCreature::FPrint* FCreature::LastPrint() const
{
    return ContactPrint&&ContactPrint->Mesh.Get()==Hide&&ContactPrint->Compression.Num()==Pose.Num()?ContactPrint.Get():nullptr;
}

V FCreature::SocketVertex(int i) const
{
    // Attach to the visible membrane, not the underlying pressure node.
    const auto* Mesh=Hide->GetProcMeshSection(0);
    return Mesh&&Mesh->ProcVertexBuffer.Num()==Pose.Num()?Mesh->ProcVertexBuffer[i].Position:Pose[i];
}

// Carry a contact lift out along the actual welded fibres. The surface
// starts within the strain limit. Moving only along N preserves the
// transverse component of each fibre. Its remaining length sets how
// far one end can rise before it must lift its neighbour too.
static void LiftFold(const FScan& D,TArray<V>& Points,bool Open,int Corner,V Step,
                     TArray<int,TInlineAllocator<128>>& Changed,const TMap<int,FSkinPlanes>& Seats)
{
    const V N=Step.GetSafeNormal();
    struct FLift { int Id; double Distance; };
    TArray<FLift,TInlineAllocator<32>> Front;
    auto Raise=[&](int Id,double Distance) {
        // A short fibre can transmit a second lift back into a previous
        // support. Clip that travel on the same ray as the driving
        // corner. ReleaseFolds shares any excess the weld cannot carry.
        if(Id!=Corner) if(const auto* Stops=Seats.Find(D.Fan[Id].X)) for(const auto& Seat:*Stops) {
            const double Into=-(Seat.Normal|N);
            if(Into<=0.) continue;
            const double Room=(Points[Id]|Seat.Normal)-Seat.Height;
            if(Room<=0.) return;
            Distance=FMath::Min(Distance,Room/Into);
        }
        if(Distance<1.e-9) return;
        const V Moved=Points[Id]+N*Distance;
        int Copy=Id;
        do {
            Points[Copy]=Moved;
            Copy=D.NextCopy[Copy];
        } while(Copy!=Id);
        Changed.Add(Id);
        Front.Add({Id,Distance});
    };
    if(N.IsZero()) return;
    Raise(Corner,Step.Size());
    // Spread as a wave. A depth-first walk along a taut grid can
    // revisit the same corner through every longer path first.
    for(int Head=0;Head<Front.Num();++Head) {
        const auto From=Front[Head];
        for(int k=D.StretchOffset[From.Id];k<D.StretchOffset[From.Id+1];++k) {
            const auto& Link=D.StretchEdges[k];
            if(!(Open?Link.Open:Link.Closed)) continue;
            const V Gap=Points[From.Id]-Points[Link.Vertex];
            const double Limit2=4.5*4.5*Link.RestSquared;
            const double Excess=Gap.SizeSquared()-Limit2;
            if(Excess<=0.) continue;
            const double Along=Gap|N;
            if(Along<=0.) continue;
            // Do not advance a neighbour farther than the driving point.
            // Leave a narrow margin so roundoff cannot undo the seat.
            const double Slack=FMath::Sqrt(FMath::Max(.0,Along*Along-Excess));
            const double Carry=FMath::Min(From.Distance,Along-.98*Slack);
            if(Carry>1.e-8) Raise(Link.Vertex,Carry);
        }
    }
}

// The last motion sweep can carry one foot over the corner of a
// second rotating plate. Its pressure nodes must keep the paid stroke,
// but the skin between them can still bend round the solid. Fit actual
// skin triangles against the *current* hulls, revisiting fixed supports
// after a moving contact, without applying a second impulse.
static void SeatLoadedSkin(const FScan& D,TArray<V>& Points,bool Open,const FCreature& G,
    const FCreature::FLoadedSkin& SkinBed)
{
    const FTransform& SkinFrame=G.Hide->GetComponentTransform();
    const V Chest=G.Pos();
    const double PadWidth=G.Radius()*FCreature::PadScale(1.);
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_SeatLoadedSkin);
    const auto& Faces=Open?D.Extended:D.Index;
    constexpr int BatchSize=FScan::FoldBatch;
    TArray<FBox,TInlineAllocator<128>> Groups[4];
    TArray<int,TInlineAllocator<128>> Changed;
    // At a joint, seating a weld on one member can put it straight
    // back inside its neighbour. Keep the surviving tangents in the
    // same space as the weld, including across compound hulls.
    TMap<int,FSkinPlanes> Creases;
    const V Inside=SkinFrame.InverseTransformPosition(Chest);
    auto SeatWeld=[&](int Id,V Stroke,int Pass) {
        const V From=Points[Id];
        V To=From+Stroke;
        if(Pass>=2) {
            const V N=Stroke.GetSafeNormal();
            if(N.IsZero()) return;
            HoldSkinPoint(Creases.FindOrAdd(D.Fan[Id].X),Inside,To,N,To|N);
        }
        LiftFold(D,Points,Open,Id,(To-From).GetClampedToMaxSize(.21),Changed,Creases);
    };
    FBox LimbBounds[4];
    for(int Pass=0;Pass<12;++Pass) {
        for(int k=0;k<4;++k) {
            if(G.Severed&(1<<k)) continue;
            Groups[k].Reset();
            LimbBounds[k].Init();
            for(int j=0;j<D.LimbFaces[k].Num();j+=BatchSize) {
                FBox Bounds(ForceInit);
                D.FoldCorners(k,j,Faces.Num(),0,[&](int i,bool) {Bounds+=Points[i];});
                LimbBounds[k]+=Bounds;
                Groups[k].Add(Bounds);
            }
        }
        Changed.Reset();
        for(const auto* Set:{&SkinBed.Loose,&SkinBed.Backing}) for(auto* Rigid:*Set) {
            VisitContactHulls(*Rigid,[&](const auto& Hull,const FTransform& BodyFrame,const FBox& Box) {
                const FTransform Local=SkinFrame.GetRelativeTransform(BodyFrame);
                const FBox Around=Box.TransformBy(Local.Inverse());
                const V Centre=BodyFrame.InverseTransformPosition(Chest);
                Chaos::FVec3 Axis;
                const double Gap=Hull.PhiWithNormal(Centre,Axis);
                if(Gap<=0.) return;
                const FSkinPlane Bearing{Axis,(Centre|Axis)-Gap};
                // A dislodged tube can cross the middle of a large torso
                // triangle without touching a single corner. The pad lists
                // below deliberately contain no torso-only faces. Narrow
                // the test to thin loose shafts and overlapping face batches.
                const V Extent=Box.GetExtent();
                const double Width=FMath::Max(Extent.X,Extent.Y);
                if(Set==&SkinBed.Loose&&Width<.11*G.Radius()&&Extent.Z>4.*Width) {
                    for(int Start=0;Start<Faces.Num();Start+=FScan::SweepBatch) {
                        FBox Region(ForceInit);
                        for(int i=Start;i<FMath::Min(Start+FScan::SweepBatch,Faces.Num());++i) Region+=Points[Faces[i]];
                        if(!Region.Intersect(Around)) continue;
                        const int End=FMath::Min(Start+FScan::SweepBatch,Faces.Num());
                        for(int First=Start;First<End;First+=3) {
                            V P[3];
                            FBox Span(ForceInit);
                            bool Limb=false;
                            for(int j=0;j<3;++j) {
                                const int Id=Faces[First+j];
                                const int Bone=D.Bones[Id].R;
                                if(Bone>0&&Bone<=12) {Limb=true;break;}
                                P[j]=Local.TransformPosition(Points[Id]);
                                Span+=P[j];
                            }
                            if(Limb||!Span.Intersect(Box)) continue;
                            V Witness;
                            if(ProbeTriangle(Hull,P[0],P[1],P[2],Witness,.04)<=.04) continue;
                            // One chest-side tangent for all three corners.
                            // SeatWeld keeps adjacent folds and their strain
                            // limit in the same solve as the limbs.
                            for(int j=0;j<3;++j) {
                                const int Id=Faces[First+j];
                                const double Lift=Bearing.Height+FSkinPlane::Clearance-(Local.TransformPosition(Points[Id])|Axis);
                                if(Lift>0.) SeatWeld(Id,Local.InverseTransformVector(Axis*Lift),Pass);
                            }
                        }
                    }
                }
                for(int k=0;k<4;++k) {
                    if((G.Severed&(1<<k))||!LimbBounds[k].IsValid||!LimbBounds[k].Intersect(Around)) continue;
                    const auto& Limb=D.LimbFaces[k];
                    const V Heel=Local.TransformPosition(SkinBed.Heel[k]);
                    TOptional<FSkinPlane> Common;
                    TSet<int,DefaultKeyFuncs<int>,TInlineSetAllocator<32>> SharedFans;
                    TArray<int,TInlineAllocator<32>> ContactFront;
                    for(int g=0;g<Groups[k].Num();++g) {
                        if(!Groups[k][g].IsValid||!Groups[k][g].Intersect(Around)) continue;
                        const int Stop=FMath::Min(Limb.Num(),(g+1)*BatchSize);
                        for(int n=g*BatchSize;n<Stop&&Limb[n]<Faces.Num();++n) {
                            const int First=Limb[n];
                            V P[3];
                            FBox Span(ForceInit);
                            for(int j=0;j<3;++j) {
                                P[j]=Local.TransformPosition(Points[Faces[First+j]]);
                                Span+=P[j];
                            }
                            if(!Span.Intersect(Box)) continue;
                            const double Slack=FMath::Min3(P[0]|Axis,P[1]|Axis,P[2]|Axis)-Bearing.Height;
                            if(Slack>=-.04) continue;
                            // A foot may straddle a beam, but an internal
                            // end cap shared by two hulls cannot bear it.
                            const V* Pad=Pass<2?FoldBearing(D,First,SkinBed.Embedded[k],Heel):nullptr;
                            FSkinPlane Seat=Bearing;
                            if(Seat.SeatFold(Hull,Box,P,Centre,Pad,Slack)>=-.04) continue;
                            V Witness;
                            if(ProbeTriangle(Hull,P[0],P[1],P[2],Witness,.04)<=.04) continue;
                            // A narrow member can emerge between two clear corners.
                            // If a crossing persists, keep neighbouring faces on
                            // the same side, including those on a fixed shaft.
                            const V Half=Box.GetExtent();
                            const double Gauge=.11*SkinFrame.GetScale3D().X;
                            const double HalfLength=Half.GetMax();
                            const double Cross=Half.X==HalfLength?FMath::Max(Half.Y,Half.Z):
                                Half.Y==HalfLength?FMath::Max(Half.X,Half.Z):FMath::Max(Half.X,Half.Y);
                            const bool Shaft=Pass>0&&Cross<=Gauge&&HalfLength>4.*Cross;
                            if(Shaft||(Set==&SkinBed.Loose&&Box.GetSize().GetMin()<=PadWidth)) {
                                if(!Common.IsSet()) {
                                    FSkinPlane Side=Bearing;
                                    if(!SkinBed.Embedded[k]) GuideCalf(Hull,Centre,Axis,Gap,Heel,Side.Normal,Side.Height);
                                    Common=Side;
                                }
                                Seat=Common.GetValue();
                            }
                            ContactFront.Reset();
                            for(int j=0;j<3;++j) {
                                const int Id=Faces[First+j];
                                const V Here=Local.TransformPosition(Points[Id]);
                                const double Lift=Seat.Height+FSkinPlane::Clearance-(Here|Seat.Normal);
                                if(Lift<=0.) continue;
                                const V Step=Local.InverseTransformVector(Seat.Normal*Lift);
                                SeatWeld(Id,Step,Pass);
                                if(!Shaft) continue;
                                SharedFans.Add(D.Fan[Id].X);
                                ContactFront.Add(Id);
                            }
                            // Lifting one face can move the crossing onto the
                            // next one. Follow the actual welded surface until
                            // it clears the finite member, in either scan order.
                            // The frontier contains only lifts from this seat.
                            for(int h=0;h<ContactFront.Num();++h) {
                                const int Id=ContactFront[h];
                                for(int e=D.StretchOffset[Id];e<D.StretchOffset[Id+1];++e) {
                                    const auto& Link=D.StretchEdges[e];
                                    if(!(Open?Link.Open:Link.Closed)) continue;
                                    // Adjacent corners and UV copies can reach the same weld.
                                    // Share one stroke per seat, leaving direct hits free to lift.
                                    const int Fan=D.Fan[Link.Vertex].X;
                                    if(SharedFans.Contains(Fan)) continue;
                                    const V Peer=Local.TransformPosition(Points[Link.Vertex]);
                                    const double Room=Seat.Height+FSkinPlane::Clearance-(Peer|Seat.Normal);
                                    if(Room<=0.) continue;
                                    V Move=FSkinPlane::FoldTravel(Hull,Box,Peer,Seat.Normal,FMath::Min(Gauge,Room));
                                    // A cable can lie wholly inside a triangle
                                    // while its three vertices are clear.
                                    const auto FacesAt=D.Fan[Link.Vertex];
                                    bool Crossing=false;
                                    for(int m=FacesAt.X;m<FacesAt.Y;++m) {
                                        const int f=3*D.Adjacent[m];
                                        if(f>=Faces.Num()) continue;
                                        const V A=Local.TransformPosition(Points[Faces[f]]);
                                        const V B=Local.TransformPosition(Points[Faces[f+1]]);
                                        const V C=Local.TransformPosition(Points[Faces[f+2]]);
                                        if(!Box.Intersect(FBox(A.ComponentMin(B).ComponentMin(C),A.ComponentMax(B).ComponentMax(C)))) continue;
                                        if(ProbeTriangle(Hull,A,B,C,Witness,.04)>.04) {Crossing=true;break;}
                                    }
                                    if(Crossing) Move=Seat.Normal*FMath::Min(Room,.21*SkinFrame.GetScale3D().X);
                                    if(Move.IsZero()) continue;
                                    SharedFans.Add(Fan);
                                    const V Stroke=Local.InverseTransformVector(Move);
                                    if(Crossing) SeatWeld(Link.Vertex,Stroke,Pass);
                                    else LiftFold(D,Points,Open,Link.Vertex,Stroke,Changed,Creases);
                                    if(Crossing) ContactFront.Add(Link.Vertex);
                                }
                            }
                        }
                    }
                }
            });
        }
        if(Changed.IsEmpty()) break;
        // Contact cannot override the strain limit, even when a gap
        // closes completely between two moving supports.
        D.ReleaseFolds(Points,Open,{},Changed);
    }
}

void FCreature::PublishSkin(const FScan& D,bool KeepSockets,const FLoadedSkin* SkinBed)
{
    // LoadScan reverses the winding of the entire sculpt. Deciding
    // direction from the current angle to the bind pose flipped the
    // highlight by 180 degrees as a loaded fold turned past vertical.
    const bool Open=Tendon->IsVisible();
    const auto& Faces=Open?D.Extended:D.Index;
    // Pose carries the contact solver's paid motion. Its nodes can
    // still be recovering from opposing loads. The render skin spans
    // those nodes elastically regardless of their remaining travel.
    TArray<V> SkinPose=Pose;
    const auto* Existing=Hide->GetProcMeshSection(0);
    TConstArrayView<FProcMeshVertex> Submitted;
    if(KeepSockets&&Existing&&Open==OpenShoulder&&Existing->ProcVertexBuffer.Num()==Pose.Num())
        Submitted=MakeConstArrayView(Existing->ProcVertexBuffer);
    // A chip pressing after the limb pass adds to the compressed
    // surface that was just drawn, including any plate underneath.
    if(!Submitted.IsEmpty()) if(const auto* Print=LastPrint())
        for(int i=0;i<SkinPose.Num();++i) SkinPose[i]-=Print->Compression[i];
    // A pressure node can be far from its unloaded joint inside a
    // compressed fold. It must still spend a full stroke to recover.
    // Reject only the outward draw of the visible membrane beyond
    // both the moving anatomy and the width of its own pad. Never
    // use last frame's stretched surface to extend either allowance.
    if(SkinBed) {
        const auto Free=SkinBed->FreeSurface;
        const FBox Envelope(Free.GetData(),Free.Num());
        const double Width=PadScale(1.),Draw=SkinBed->PadDraw;
        for(int i=0;i<SkinPose.Num();++i) {
            const double Gap=V::DistSquared(SkinPose[i],Free[i]);
            if(Gap<=Width*Width) continue;
            const double Outside=Envelope.ComputeSquaredDistanceToPoint(SkinPose[i]);
            const double PastBody=FMath::SmoothStep(Draw*Draw,4.*Draw*Draw,Outside)*
                FMath::SmoothStep(Width*Width,FMath::Square(Width+Draw),Gap);
            // A sole left on a ledge can rise through the whole torso
            // without leaving its box. Release outward pulls past one pad
            // diameter from the moving joint, leaving core compression intact.
            const double PastJoint=FMath::SmoothStep(FMath::Square(2.*Width),FMath::Square(2.*Width+Draw),Gap)*
                FMath::SmoothStep(1.,FMath::Square(1.+Draw),SkinPose[i].SizeSquared());
            const double Peel=FMath::Max(PastBody,PastJoint);
            if(Peel>0.) SkinPose[i]=FMath::Lerp(SkinPose[i],Free[i],Peel);
        }
    }
    D.ReleaseFolds(SkinPose,Open,Submitted);
    if(SkinBed&&SkinBed->HasContacts()) SeatLoadedSkin(D,SkinPose,Open,*this,*SkinBed);
    // A pressure node can travel only one recovery stroke per step.
    // Preserve its offset from the bounded membrane. Re-publishing a
    // pose must never spend a second stroke or displace its socket.
    if(ContactPrint&&UsesPads()) {
        ContactPrint->Mesh=Hide;
        ContactPrint->Bounds=FBox(Pose.GetData(),Pose.Num());
        ContactPrint->Compression.SetNumUninitialized(Pose.Num());
        for(int i=0;i<Pose.Num();++i) ContactPrint->Compression[i]=Pose[i]-SkinPose[i];
    }
    FaceFrames.SetNumUninitialized(Faces.Num()/3);
    ParallelFor(TEXT("MantleAreas"),FaceFrames.Num(),2048,[&](int i) {
        const int a=Faces[i*3],b=Faces[i*3+1],c=Faces[i*3+2];
        const V B=SkinPose[b]-SkinPose[a],C=SkinPose[c]-SkinPose[a];
        const V Normal=C^B;
        const auto Slope=D.GrainSlope[i];
        FaceFrames[i]={Normal,FVector3f((B*Slope.X+C*Slope.Y).GetSafeNormal()),float(Normal.Size())};
    });
    Normals.SetNumUninitialized(SkinPose.Num());
    Tangents.SetNumUninitialized(SkinPose.Num());
    SkinDraw.SetNumUninitialized(SkinPose.Num());
    ParallelFor(TEXT("MantleNormals"),Normals.Num(),2048,[&](int i) {
        V N=V::ZeroVector,Along=V::ZeroVector;
        double Area=0.,Rest=0.;
        const auto Range=D.Fan[i];
        const bool Split=D.NextCopy[i]!=i;
        for(int j=Range.X;j<Range.Y;j++) {
            const int Face=D.Adjacent[j];
            if(Face>=FaceFrames.Num()) break;
            const auto& Frame=FaceFrames[Face];
            N+=Frame.Normal;
            Area+=Frame.Area2;
            Rest+=D.RestArea2[Face];
            // A welded seam shares a normal. Its two atlas islands
            // can still run in entirely different directions.
            if(!Split||Faces[3*Face]==i||Faces[3*Face+1]==i||Faces[3*Face+2]==i)
                Along+=V(Frame.Axis);
        }
        // With the same amount of tissue, thickness falls as area grows.
        // Sum the unsigned triangle areas on both sides of a UV seam.
        // The length of the averaged normal would thin a fold as it opens.
        // Stretch thins a patch. When it shortens, the same welded
        // area supplies excess skin for the fine folds in the shader.
        SkinDraw[i]=FVector2D(Area>Rest&&Rest>0.?1.-Rest/Area:0.,Area<Rest?1.-Area/Rest:0.);
        // A collapsed fold may have almost no oriented area. Borrow
        // the adjacent moving surface before falling back to the scan.
        if(N.SizeSquared()<1.e-12) {
            for(int j=Range.X;j<Range.Y;j++) {
                const int Face=D.Adjacent[j];
                if(Face>=FaceFrames.Num()) break;
                for(int c=0;c<3;c++) {
                    const auto Other=D.Fan[Faces[3*Face+c]];
                    if(Other.X==Range.X) continue;
                    for(int k=Other.X;k<Other.Y;k++) {
                        const int Nearby=D.Adjacent[k];
                        if(Nearby>=FaceFrames.Num()) break;
                        N+=FaceFrames[Nearby].Normal;
                    }
                }
            }
        }
        Normals[i]=N.GetSafeNormal(1.e-24,D.N[i]);
        Tangents[i]=D.Tangents[i];
        V Axis=V::VectorPlaneProject(Along,Normals[i]);
        if(!Axis.Normalize()&&Range.X<Range.Y&&D.Adjacent[Range.X]<FaceFrames.Num()) {
            const int First=3*D.Adjacent[Range.X];
            const V Edge=SkinPose[Faces[First+1]]-SkinPose[Faces[First]];
            Axis=V::VectorPlaneProject(Edge,Normals[i]).GetSafeNormal();
        }
        Tangents[i].TangentX=Axis;
    });
    // Share the reflecting plane of the loaded mantle across the join.
    // The local sculpt normal alone faces out of the closed cap.
    for(int k=0;k<D.Rims.Num();k++) {
        const double OpenAmount=k?1.:!Open?0.:(!Charge&&!Swing&&!Recovery)?1.:FMath::SmoothStep(.0,.67,ShoulderOpen());
        // Carry longitudinal fibres back into the moving pectoral fan.
        // Leave the injury channels anchored to their original vertices.
        if(!k) {
            for(const auto& Point:D.Insertions[0].Region) {
                uint8& Cover=Pigment[Point.Vertex].A;
                Cover=FMath::Min<int32>(Cover,FMath::RoundToInt(255.*(1.-Point.Sheath*OpenAmount)));
            }
        } else {
            for(const auto& Point:D.Insertions[k].Collar) {
                const double Band=Point.Influence*Point.Influence;
                uint8& Cover=Pigment[Point.Vertex].A;
                Cover=FMath::Min<int32>(Cover,FMath::RoundToInt(255.*(1.-.57*Band)));
            }
        }
        if(OpenAmount<=0.) continue;
        const auto& Ring=D.Rims[k];
        V Centre=V::ZeroVector,Axis=V::ZeroVector;
        for(int i:Ring) Centre+=SkinPose[i];
        Centre/=Ring.Num();
        for(int j=0;j<Ring.Num();j++)
            Axis+=(SkinPose[Ring[j]]-Centre)^(SkinPose[Ring[(j+1)%Ring.Num()]]-Centre);
        Axis.Normalize();
        for(const auto& Point:D.Insertions[k].Collar) {
            const int i=Point.Vertex;
            const V Side=V::VectorPlaneProject(SkinPose[i]-Centre,Axis).GetSafeNormal();
            const V Normal=(Side+Axis*.13).GetSafeNormal();
            const double Mix=OpenAmount*FMath::Square(Point.Influence)*.94;
            Normals[i]=FMath::Lerp(Normals[i],Normal,Mix).GetSafeNormal();
            V Along=V(Tangents[i].TangentX);
            if(!k) {
                const double Exposed=1.-Pigment[i].A/255.;
                const V Across=(Axis^Side).GetSafeNormal();
                Along=FMath::Lerp(Along,Across,Exposed);
                if(Exposed>.5) Tangents[i].bFlipTangentY=false;
            }
            Tangents[i].TangentX=V::VectorPlaneProject(Along,Normals[i]).GetSafeNormal();
        }
    }
    if(Open!=OpenShoulder||!Existing||Existing->ProcVertexBuffer.Num()!=SkinPose.Num()) {
        Hide->CreateMeshSection(0,SkinPose,Faces,Normals,D.UV,D.Grain,SkinFilm,SkinDraw,Pigment,Tangents,false);
        OpenShoulder=Open;
    } else Hide->UpdateMeshSection(0,SkinPose,Normals,{},{},SkinFilm,SkinDraw,Pigment,Tangents);
    SkinCuts=Severed;
    SeamSources.Empty();
    // An empty update preserves the old UVs. Publish the last dry
    // frame once before returning to the ordinary empty input.
    if(!Fouled&&FilmLife<=0.f) SkinFilm.Reset();
}

// A cut keeps a collision hull for momentum and a local elastic field for
// compression, adhesion and release. Only a moving cut needs a rest copy.
void FStreet::LoadTissue(UPrimitiveComponent* Body,V ForcePoint,V Direction,double Strength)
{
    auto& Cut=Offcuts.FindOrAdd(Body);
    if(!Cut.Surface) {
        Cut.Surface=Cast<Skin>(Body);
        if((!Cut.Surface||!Cut.Surface->GetNumSections())&&Body->GetNumChildrenComponents())
            Cut.Surface=Cast<Skin>(Body->GetChildComponent(0));
        if(!Cut.Surface) {Offcuts.Remove(Body);return;}
        auto* Section=Cut.Surface->GetProcMeshSection(0);
        FBox Bounds(ForceInit);
        for(const auto& Vertex:Section->ProcVertexBuffer) {
            Cut.Rest.Add(Vertex.Position);
            Cut.Normal.Add(Vertex.Normal);
            Bounds+=Vertex.Position;
        }
        Cut.Center=Bounds.GetCenter();
        Cut.Scale=Bounds.GetExtent().GetMax();
        const auto* Part=Parts.Find(Body);
        if(Part&&Part->Kind==FPart::Meat&&(Part->Leg>=0||Part->Finish==TEXT("cut"))) {
            // Skin, muscle, fascia and marrow use the same positions.
            // Fit their shared edge once, before drawing any section.
            Cut.CutSkin=MakeShared<FScan>();
            auto& Scan=*Cut.CutSkin;
            Scan.P=Cut.Rest;
            for(int s=0;s<Cut.Surface->GetNumSections();++s) {
                const auto* CutLayer=Cut.Surface->GetProcMeshSection(s);
                if(CutLayer&&CutLayer->ProcVertexBuffer.Num()==Scan.P.Num())
                    for(uint32 Index:CutLayer->ProcIndexBuffer) Scan.Index.Add(Index);
            }
            TMap<V,int32> Unique;
            TArray<int32> Weld;
            for(int i=0;i<Scan.P.Num();++i) Weld.Add(Unique.FindOrAdd(Scan.P[i],i));
            Scan.BindFans(Weld);
        }
        if(Part&&Part->Kind==FPart::Meat&&
           (Part->Finish==TEXT("rat")||Part->Finish==TEXT("cat")||Part->Finish==TEXT("dog"))) {
            Cut.Limbs.SetNum(11);
            Cut.Travel=Body->GetPhysicsLinearVelocity();
        }
    }
    const FTransform& SkinFrame=Cut.Surface->GetComponentTransform();
    V Local=(SkinFrame.InverseTransformPosition(ForcePoint)-Cut.Center)/Cut.Scale;
    V Axis=SkinFrame.InverseTransformVectorNoScale(Direction).GetSafeNormal();
    Cut.Field.Strike(Up+Local.GetClampedToMaxSize(.88),Axis,Strength);
}

void FStreet::RelaxTissue(float Dt)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_RelaxTissue);
    for(auto It=Offcuts.CreateIterator();It;++It) {
        auto& Cut=It.Value();
        if(!Cut.Limbs.IsEmpty()&&Cut.Fallen>.94&&Cut.Release.IsEmpty()&&!Cut.Field.Awake&&
           !It.Key()->IsAnyRigidBodyAwake()) continue;
        Cut.Field.Step(Dt);
        constexpr double ReleaseSpring=177.;
        V Unseat=V::ZeroVector;
        if(!Cut.Release.IsEmpty()) {
            Unseat=Cut.Surface->GetComponentTransform().InverseTransformVector(Cut.ReleaseShift);
            for(double Left=Dt;Left>0;Left-=.006) {
                double Step=FMath::Min(Left,.006);
                Cut.Rate-=(Cut.Extension*ReleaseSpring+Cut.Rate*18.6)*Step;
                Cut.Extension+=Cut.Rate*Step;
            }
            if(FMath::Abs(Cut.Extension)+FMath::Abs(Cut.Rate)*.06<.003) Cut.Release.Reset();
        }
        Cut.Pose.SetNumUninitialized(Cut.Rest.Num());
        for(int i=0;i<Cut.Rest.Num();i++) {
            V Local=(Cut.Rest[i]-Cut.Center)/Cut.Scale;
            Cut.Pose[i]=Cut.Rest[i]+Cut.Field.Sample(Up+Local)*Cut.Scale;
            if(!Cut.Release.IsEmpty()) Cut.Pose[i]+=(Cut.Release[i]+Unseat)*Cut.Extension;
        }
        if(!Cut.Limbs.IsEmpty()) RelaxAnimal(It.Key(),Cut,Dt);
        if(Cut.CutSkin) Cut.CutSkin->ReleaseFolds(Cut.Pose,false);
        for(int s=0;s<Cut.Surface->GetNumSections();s++) {
            auto* Section=Cut.Surface->GetProcMeshSection(s);
            if(Section->ProcVertexBuffer.Num()!=Cut.Rest.Num()) continue;
            Cut.N.Init(V::ZeroVector,Cut.Rest.Num());
            const auto& Tri=Section->ProcIndexBuffer;
            for(int j=0;j<Tri.Num();j+=3) {
                int a=Tri[j],b=Tri[j+1],c=Tri[j+2];
                V Area=(Cut.Pose[b]-Cut.Pose[a])^(Cut.Pose[c]-Cut.Pose[a]);
                if((Area|Cut.Normal[a])<0) Area=-Area;
                Cut.N[a]+=Area;Cut.N[b]+=Area;Cut.N[c]+=Area;
            }
            for(int j=0;j<Cut.N.Num();j++)
                Cut.N[j]=(Cut.N[j].GetSafeNormal()*.85+Cut.Normal[j]*.15).GetSafeNormal();
            if(s==0&&!Cut.Plumage.IsEmpty()) {
                // The wing is still being pulled as the breast crosses rest.
                // Include inward kinetic energy in the remaining amplitude,
                // then convert area to radius. Rebound cannot restore plumage.
                const double PullEnergy=FMath::Square(FMath::Max(0.,Cut.Extension))+
                    FMath::Square(FMath::Min(0.,Cut.Rate))/ReleaseSpring;
                const double Cover=Cut.Release.IsEmpty()?0.:
                    FMath::Min(Cut.Plumage[0].Y,FMath::Sqrt(FMath::Sqrt(PullEnergy)));
                for(auto& UV:Cut.Plumage) UV.Y=Cover;
                Cut.Surface->UpdateMeshSection(s,Cut.Pose,Cut.N,{},{},{},Cut.Plumage,{},{});
                if(Cover==0.) Cut.Plumage.Reset();
            } else Cut.Surface->UpdateMeshSection(s,Cut.Pose,Cut.N,{},{},{});
        }
        if(!Cut.Field.Awake&&Cut.Release.IsEmpty()&&Cut.Limbs.IsEmpty()) It.RemoveCurrent();
    }
}

