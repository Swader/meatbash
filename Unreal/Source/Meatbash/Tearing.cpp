#include "Simulation.h"

void FStreet::Tear(FCreature& G,float Dt)
{
    UPrimitiveComponent* Piece=G.Torn.Get();
    if(!G.Fibres) return;
    if(!Piece||G.Mass<=0) {G.Fibres->SetVisibility(false);return;}
    G.TearTime+=Dt;
    constexpr int Bundles=FCreature::Bundles,Rings=FCreature::TieRings,Sides=FCreature::TieSides;
    const auto& FrameOf=G.Hide->GetComponentTransform();
    const int32 Bite=G.TearLinks.Num()==1&&G.TearLinks[0].Limb==INDEX_NONE?G.TearLinks[0].Mantle:INDEX_NONE;
    V Root=FrameOf.TransformPosition(G.Pose.IsValidIndex(Bite)?G.SocketVertex(Bite):G.TearAt+G.Tissue.Sample(G.TearAt));
    V Tip=Piece->GetComponentLocation();
    V Start[Bundles],End[Bundles];
    const bool Anchored=G.CutCenter!=INDEX_NONE&&G.TearLinks.Num()==Bundles;
    if(Anchored) {
        // Every pair started as the same vertex. The wound closes on
        // the mantle while the detached skin recoils on its own body.
        const auto& Limb=CastChecked<Skin>(Piece)->GetProcMeshSection(0)->ProcVertexBuffer;
        Root=Tip=V::ZeroVector;
        for(int j=0;j<Bundles;j++) {
            const auto& Pair=G.TearLinks[j];
            Start[j]=FrameOf.TransformPosition(G.SocketVertex(Pair.Mantle));
            End[j]=Piece->GetComponentTransform().TransformPosition(Limb[Pair.Limb].Position);
            Root+=Start[j];Tip+=End[j];
        }
        Root/=Bundles;Tip/=Bundles;
    }
    const double Length=V::Distance(Root,Tip);
    // A small cut exposes a shorter fan than the root of a severed
    // limb. Use the actual section of the separation, in centimetres.
    // The physical section is set at injury. Neither squeezing
    // underneath a slab nor a changing procedural mesh bound can
    // change the length of fibre available to stretch.
    const auto* Cut=Anchored||G.Pose.IsValidIndex(Bite)?Parts.Find(Piece):nullptr;
    const double RadiusAtCut=Cut?Cut->Size.GetMax():G.Radius();
    // The projected rim scales with this detached limb. The formula
    // for a partial bite or a cut without a matched limb stays local.
    const double SectionRatio=Anchored&&Cut&&Cut->Leg>=0&&Cut->Leg<4?
        LoadScan(Cut->Finish)[0].SectionRatio[Cut->Leg]:.41;
    const double Section=Cut?RadiusAtCut*SectionRatio:FMath::Min(RadiusAtCut*.41,double(Piece->Bounds.SphereRadius));
    const double Limit=RadiusAtCut*.43+Section*4.38;
    if(CounterRun&& &G==&Rival)
        UE_LOG(LogTemp,Display,TEXT("Tissue bridge %.3f length %.1f limit %.1f speed %.1f vertical %.1f"),
            Time,Length,Limit,Piece->GetPhysicsLinearVelocity().Size(),Piece->GetPhysicsLinearVelocity().Z);
    if(Length>Limit||G.TearTime>.63f) {
        G.Torn=nullptr;
        G.Fibres->SetVisibility(false);
        Sound(TEXT("rip2"),Tip,.6f);
        return;
    }
    V Axis=(Tip-Root).GetSafeNormal(1.e-6,Up);
    V Tangent,Side;
    Axis.FindBestAxisVectors(Tangent,Side);
    const double Strain=FMath::Clamp(Length/Limit,0.,1.);
    G.TensionPeak=FMath::Max(G.TensionPeak,float(Strain));
    // Pull along each surviving attachment. A spinning heel can load
    // one edge of the cut while the opposite side is already slack.
    double Broken[Bundles];
    V Pull=V::ZeroVector;
    for(int j=0;j<Bundles;j++) {
        if(!Anchored) {
            const double Phase=j*2.399963;
            const V Offset=(Tangent*FMath::Cos(Phase)+Side*FMath::Sin(Phase))*Section*(.21+.095*(j%5));
            Start[j]=Root+Offset;End[j]=Tip+Offset*.51;
        }
        const V Path=End[j]-Start[j];
        const double Span=Path.Size();
        const double Stretch=FMath::Min(1.,Span/Limit);
        double Peak=G.TensionPeak;
        if(Anchored) {
            auto& Link=G.TearLinks[j];
            Link.Peak=FMath::Max(Link.Peak,Stretch);
            Peak=Link.Peak;
        }
        Broken[j]=FMath::SmoothStep(.31+j*.042,.45+j*.043,FMath::Max(Peak,G.TearTime/.63));
        const double Extension=Span-RadiusAtCut*.34;
        if(Extension<=0.||Broken[j]>=1.) continue;
        const V Line=Path/Span;
        const V Relative=Piece->GetPhysicsLinearVelocityAtPoint(End[j])-G.Body->GetPhysicsLinearVelocityAtPoint(Start[j]);
        const double Load=FMath::Max(0.,Extension*(192.+Stretch*113.)+(Relative|Line)*44.);
        const V Traction=Line*(Load*FMath::Square(1.-Broken[j])/Bundles);
        Piece->AddForceAtLocation(-Traction,End[j]);
        G.Body->AddForceAtLocation(Traction,Start[j]);
        Pull+=Traction;
    }
    const double Tension=Pull.Size();
    if(Review&&Anchored&&Frame%2==0)
        UE_LOG(LogTemp,Display,TEXT("Torn attachment %.3f length %.2f limit %.2f pull %.1f age %.3f"),
            Time,Length,Limit,Tension,G.TearTime);
    if(Tension>0.) {
        const V Direction=Pull/Tension;
        V Local=G.Hide->GetComponentQuat().UnrotateVector(Direction);
        // The lattice and detached tissue use radii as local units.
        // Transfer the same tension as the bodies, scaled by inertia.
        G.Tissue.Strike(G.TearAt,Local,-Dt*Tension/(G.Body->GetMass()*G.Radius()));
        double Radius=FMath::Max(3.,Piece->Bounds.SphereRadius);
        LoadTissue(Piece,Root,-Direction,-Dt*FMath::Min(135.,Tension/(Piece->GetMass()*Radius)));
    }
    G.Fibres->SetWorldLocation(Root);
    G.Fibres->SetVisibility(true);
    TArray<V> P,N;
    TArray<FVector2D> UV;
    TArray<int32> Faces;
    TArray<FProcMeshTangent> T;
    bool New=G.Fibres->GetNumSections()==0;
    for(int j=0;j<Bundles;j++) {
        const double Phase=j*2.399963;
        // Once the first gap opens the material on either side can
        // recoil but cannot grow longer as the bodies move apart.
        // Capture each half in its own rotating frame at separation.
        const V Chord=End[j]-Start[j];
        const double Part=Broken[j];
        V RootSpan=Chord,TipSpan=Chord;
        if(Anchored&&Part>0.) {
            auto& Link=G.TearLinks[j];
            const auto& Loose=Piece->GetComponentTransform();
            if(Link.RootSpan.IsZero()) {
                Link.RootSpan=FrameOf.InverseTransformVectorNoScale(Chord);
                Link.TipSpan=Loose.InverseTransformVectorNoScale(Chord);
            }
            RootSpan=FrameOf.TransformVectorNoScale(Link.RootSpan);
            TipSpan=Loose.TransformVectorNoScale(Link.TipSpan);
        }
        constexpr int Half=Rings/2;
        for(int Bank=0;Bank<2;++Bank) {
            const bool Near=Bank==0;
            const V Span=Near?RootSpan:TipSpan;
            const V AlongFibre=Span.GetSafeNormal(1.e-6,Axis);
            const FQuat NormalFrame=FQuat::FindBetweenNormals(Axis,AlongFibre);
            const V Across=NormalFrame.RotateVector(Tangent);
            const V Over=NormalFrame.RotateVector(Side);
            const V Droop=V::VectorPlaneProject(Up,AlongFibre);
            const double Gather=1.-Part*.83;
            const int First=P.Num();
            V LooseEnd=V::ZeroVector;
            double EndRadius=0.;
            for(int s=Bank*Half;s<(Bank+1)*Half;++s) {
                const double Break=.46+.14*FMath::Cos(Phase);
                double Along=Near?double(s)/(Half-1):double(Rings-s-1)/(Half-1);
                double U=Near?Break*Along*Gather:1.-(1.-Break)*Along*Gather;
                double Sag=FMath::Sin(U*PI);
                V Center=Near?Start[j]-Root+Span*U:End[j]-Root+Span*(U-1.);
                const double Slack=FMath::Min(1.,Span.Size()/(Section*1.6))*(1.-Strain);
                Center-=Droop*Sag*(14+j*1.17)*Slack;
                Center+=Across*FMath::Sin(j+Time*17+U*4)*Sag*Slack*7;
                Center-=Droop*Along*Along*Part*(11+1.5*j);
                double Radius=(1.68+1.12*(j%3))*(1.-Part*.62)*(1.-Sag*.31)*(1.-.69*Strain);
                Radius*=1.-Part*Along*Along*.93;
                if(Along==1.) {LooseEnd=Root+Center;EndRadius=Radius;}
                for(int k=0;k<Sides;k++) {
                    V Normal=Across*FMath::Cos(2*PI*k/Sides)+Over*FMath::Sin(2*PI*k/Sides);
                    P.Add(Center+Normal*Radius);
                    N.Add(Normal);UV.Emplace(double(k)/Sides,U);
                    T.Emplace(Normal^AlongFibre,false);
                    if(New&&s&&s!=Half) {
                        int A=P.Num()-1-Sides,B=A+(k+1==Sides?1-Sides:1);
                        Faces.Append({A,A+Sides,B,B,A+Sides,B+Sides});
                    }
                }
            }
            // Only the parted end hangs freely. Sweep its actual fall,
            // excluding the two bodies it joins. Give back just the blocked
            // droop with the same profile, never the axial recoil or load.
            if(Anchored&&Part>0.) {
                const V Fall=Droop*Part*(11+1.5*j);
                if(Fall.IsNearlyZero()) continue;
                const auto Stop=Trace(LooseEnd+Fall,LooseEnd,float(EndRadius),G.Body,Piece);
                if(!Stop.IsValidBlockingHit()) continue;
                const V Relief=Fall*(1.-Stop.Time);
                for(int s=1;s<Half;++s) {
                    const int Row=First+(Near?s:Half-1-s)*Sides;
                    const V Shift=Relief*FMath::Square(double(s)/(Half-1));
                    for(int k=0;k<Sides;++k) P[Row+k]+=Shift;
                }
            }
        }
    }
    if(New) G.Fibres->CreateMeshSection(0,P,Faces,N,UV,{},T,false);
    else G.Fibres->UpdateMeshSection(0,P,N,UV,{},T);
}

void FStreet::Intake(FCreature& G,float Dt)
{
    const bool Drawing=G.Feeding&&!G.Ingest.IsZero();
    // A grip releases before the tendons have contracted. Preserve the
    // last position in body space and let the soft ends follow it home.
    G.ReachTime=FMath::Clamp(G.ReachTime+Dt*(Drawing?8.6f:-4.15f),0.f,1.f);
    auto* Skinning=G.Ribbons;
    Skinning->SetVisibility(G.ReachTime>0);
    if(G.ReachTime<=0) {G.LastMouthful=V::ZeroVector;return;}
    const V Root=G.Pos();
    if(!Drawing)
        G.LastMouthful=FMath::VInterpConstantTo(G.LastMouthful,V::ZeroVector,Dt,G.Radius()*8.7);
    // Resolve against the live meal after the physics step, not the
    // previous centre of a shrinking body. The reach solver still
    // controls whether a strand can engage in the first place.
    auto* Meal=G.Grip.Get();
    const auto* Portion=Meal?Parts.Find(Meal):nullptr;
    const double Latched=Drawing&&Portion?FMath::SmoothStep(.0,.13,double(G.Chew)):0.;
    const double Taken=Portion&&G.GripMass>0.f?FMath::Clamp(1.-Portion->Food/G.GripMass,.0,1.):0.;
    const auto Stroke=G.FeedingStroke();
    // The hull is made from the uncompressed cut. The breast and
    // torn edge can move several centimetres relative to that hull.
    // Seat each loaded fold on the nearest point of the same skin.
    const auto* MealCut=Stroke.Held&&Portion&&Portion->Finish==TEXT("cut")?Offcuts.Find(Meal):nullptr;
    const auto* LoadedCut=MealCut&&MealCut->Surface==Meal?MealCut->Surface->GetProcMeshSection(0):nullptr;
    auto GripPoint=[&](V Site) {
        if(!LoadedCut) return Site;
        const auto& GripFrame=Meal->GetComponentTransform();
        const V LocalGrip=GripFrame.InverseTransformPosition(Site);
        const auto& Nodes=LoadedCut->ProcVertexBuffer;
        const auto& Faces=LoadedCut->ProcIndexBuffer;
        // A correction shorter than the distance to the centre
        // cannot jump to the opposite side of the cut.
        double Best=LocalGrip.SizeSquared();
        V Seated=LocalGrip;
        for(int i=0;i+2<Faces.Num();i+=3) {
            const V A=Nodes[Faces[i]].Position,Bp=Nodes[Faces[i+1]].Position,C=Nodes[Faces[i+2]].Position;
            const FBox Bounds(A.ComponentMin(Bp).ComponentMin(C),A.ComponentMax(Bp).ComponentMax(C));
            if(Bounds.ComputeSquaredDistanceToPoint(LocalGrip)>=Best||((Bp-A)^(C-A)).IsNearlyZero()) continue;
            const V At=FMath::ClosestPointOnTriangleToPoint(LocalGrip,A,Bp,C);
            const double Gap2=V::DistSquared(LocalGrip,At);
            if(Gap2<Best) {Best=Gap2;Seated=At;}
        }
        return GripFrame.TransformPosition(Seated);
    };
    const V D=Stroke.Offset;
    const double Length=D.Size(),R=G.Radius();
    const V Along=D.GetSafeNormal(1.e-6,G.Facing);
    const V B=V::VectorPlaneProject(Up^G.Facing,Along).GetSafeNormal(1.e-6,Dir(Up^Along));
    const V T=B^Along;
    const auto& Mantle=LoadScan(G.Anatomy)[0];
    const auto& Lip=Mantle.Rims[0];
    const bool Anchored=G.Hide&&G.Pose.Num()==Mantle.P.Num()&&Lip.Num()>0;
    const V Mouth=Anchored?G.Socket(Lip)-Root:Along*(R*.63);
    const double Outward=FMath::SmoothStep(.13,.74,(Mouth|Along)/R);
    // A small cut needs a narrower grip than a whole carcass. Close
    // around its measured size without hiding it under the entire fan.
    const double GripWidth=Meal?FMath::SmoothStep(.06,.48,Meal->Bounds.SphereRadius/R):1.;
    const double Adherence=Stroke.Held?1.:Drawing&&Meal?
        1.-FMath::SmoothStep(.14,.68,V::Dist(G.Ingest,Root+D)/R):0.;
    const double Bite=G.JawLoad();
    // Closing draws the outer folds around the far side of the
    // shrinking cut. The lip stays over the consumed part when it
    // opens. Each new stroke travels from the catch to the throat.
    const double Envelop=Latched*Adherence*(1.-G.Squeeze);
    const double LastBite=FMath::SmoothStep(.54,.99,Taken);
    // Keep the outside of the cut exposed while the inner edge
    // tears away. Only wrap the final mouthful.
    const double Closing=FMath::SmoothStep(.73,.995,Taken);
    const double Cover=Envelop*(Closing+(1.-Closing)*(.12*Taken+.21*Bite));
    const double Parcel=Portion?FMath::Clamp(Portion->Size.GetMax()*.47/R,.04,.45):0.;
    const double Clamp=Drawing?FMath::Max(Bite,FMath::Clamp(G.Capture/.8,0.,1.)):1.;
    // As the meal moves in, the shortening muscle gathers from the
    // loaded tip toward the root. Preserve the small contact patch.
    const double Gather=Stroke.Gather*(1.-G.Squeeze);
    const double Crest=FMath::Lerp(.78,.22,Gather);
    Skinning->SetWorldLocation(Root);
    const bool New=Skinning->GetNumSections()==0;
    constexpr int Ribbons=8,Rings=26,Sides=10;
    FSkinStrip Bundle;
    auto& [P,Normals,UV,Grain,Pigment,Edges,Axes]=Bundle;
    for(int j=0;j<Ribbons;j++) {
        const double Phase=j*2.39996;
        const double Delay=.017*((j*3)%Ribbons);
        // The same folds reach and hold. Restarting their extension at
        // contact would retract the muscle just as the pull begins.
        const double Extension=FMath::SmoothStep(Delay*2.7,.54+Delay*3.4,double(G.ReachTime));
        const double Draw=G.Capture>0?1.-FMath::SmoothStep(.52,.8,double(G.Capture)):1.;
        V Out=T*FMath::Cos(Phase)+B*FMath::Sin(Phase);
        V Across=Along^Out;
        // Emerge in folds around the same living aperture used by
        // the arm. Follow one material sector through each contraction.
        V OriginFold=Mouth;
        if(Anchored) {
            const int Sector=(j*3%Ribbons)*Lip.Num()/Ribbons;
            const V Rim=G.Hide->GetComponentTransform().TransformPosition(G.Pose[Lip[Sector]])-Root;
            OriginFold+=V::VectorPlaneProject(Rim-Mouth,Along)*.54;
        }
        const V Start=FMath::Lerp(Along*R*.41+Out*R*.17,OriginFold*.81,Outward);
        const double Pull=FMath::SmoothStep(.1,.98,Extension)*Adherence;
        V Contact=D;
        if(Pull>0.) {
            const V Target=Meal->GetComponentLocation();
            V Surface;
            const V GripAxis=(Out*(.81-.62*Cover)+Along*(1.46*Cover-.49)).GetSafeNormal();
            const double Gap=Meal->GetClosestPointOnCollision(Target+GripAxis*
                (R+.82*Meal->Bounds.SphereRadius),Surface);
            if(Gap>0.) Contact+=((GripPoint(Surface)-Root)-D).GetClampedToMaxSize(R*.77)*Pull;
        }
        // Unequal primary muscles and lateral cords. Pull out the
        // folds once the tip catches, before the next bite closes.
        const double Bulk=.47+.79*FMath::Pow(FMath::Abs(FMath::Cos(Phase+.41)),3.);
        const double Slack=1.-FMath::SmoothStep(.75,2.77,(Contact-Start).Size()/R);
        // Three long folds catch first. The shorter muscles advance
        // as a mouthful is drawn in. Leave gaps between them while
        // the food is still outside the lips.
        const double Carry=1.-Pull*(1.-GripWidth)*(1.-.53*Cover);
        const double Reach=Extension*(.59+.41*Draw)*(j%3==0?1.:.44+.56*Carry);
        const double Load=Pull*FMath::Max(Clamp,1.-Slack);
        const double Width=.61+.37*Bulk;
        const double Lay=.33+1.31*Bulk;
        const double Shortening=FMath::Clamp((Contact-Start).Size()/R,.6,2.4);
        for(int i=0;i<Rings;i++) {
            double U=double(i)/(Rings-1);
            double K=FMath::Sin(U*PI);
            double Curl=FMath::Sin(U*8-Time*6+Phase);
            double Suck=FMath::Pow(.5+.5*FMath::Sin(U*10+Time*19+j),4.);
            double Jaws=FMath::SmoothStep(.46,.93,U);
            double BendBack=FMath::SmoothStep(.83,1.,U);
            const double Twist=U*5+Time*(4.4+.61*Bulk)+Phase;
            const double Arch=(.09+.117*Slack+.107*Curl)*Width*(1.-.74*Load);
            const V Spread=Out*(K*Arch+(.078+.043*Curl)*U*(1.-Pull)-BendBack*Load*.026)
                +Across*(.131*K*FMath::Cos(Twist)*(1.-.72*Load));
            V Center=Start+(Contact-Start)*(U*Reach)+Spread*(R*Reach);
            const double JawBand=FMath::SmoothStep(.34,.82,U)*(1.-BendBack);
            // Roll over the shoulders of the cut before curling back
            // in. Narrow toward the contact point without crossing it.
            Center+=Out*(R*JawBand*Cover*Parcel*.61);
            Center+=Along*((Jaws-BendBack)*R*.117*Reach);
            Center-=Up*FMath::Min(Length*.1,R*.28)*K*(1.-.87*Load)*Reach;
            const double RootWidth=.093*FMath::Square(1.-U);
            const double TipWidth=.032*Jaws*(1.-FMath::SmoothStep(.87,1.,U));
            const double Bunch=FMath::Square(FMath::Max(0.,1.-FMath::Square((U-.35-.076*Curl)/.27)));
            double Thickness=(.038+.034*Suck+RootWidth+TipWidth+.027*Bunch)*R*Bulk/
                FMath::Sqrt(1.+K*(Shortening-1.));
            Thickness*=FMath::Lerp(.46+.54*Carry,1.,1.-FMath::SmoothStep(.01,.43,U));
            Thickness*=FMath::Sqrt(Extension)*(.38+.62*Draw)*(1.-.81*BendBack)*(1.-.31*K*Load);
            if(Gather>0.) {
                const double Train=FMath::Square(FMath::Max(0.,1.-FMath::Square((U-Crest)/.33)));
                const double Fold=Gather*Train*(1.-BendBack);
                Center+=Out*(R*.073*Fold);
                Thickness+=R*Fold*(.066+.055*Bulk)/FMath::Sqrt(Lay);
            }
            const double Travel=U-(.08+.89*G.Gulp);
            const double Pulse=G.Gulp*FMath::Square(FMath::Max(0.,1.-Travel*Travel/.061));
            // The local width of the meal limits the fold. A small
            // closing bite sends a narrow wave into the thicker root.
            const double WidthLimit=FMath::Min(.163,Parcel)*(.39+.61*LastBite);
            Thickness+=Envelop*R*WidthLimit/FMath::Sqrt(Lay)*(1.-BendBack)*(.23*K+.225*Pulse+.19*JawBand*Cover);
            if(Along.Z<-.1) Center.Z=FMath::Max(Center.Z,FMath::Min(Start.Z,Contact.Z)+Thickness*.72);
            for(int s=0;s<Sides;s++) {
                double A=s*2*PI/Sides;
                const double Fold=FMath::Cos(3*A+U*7+Phase);
                const V Normal=Out*FMath::Cos(A)+Across*FMath::Sin(A);
                const V Flat=Out*(FMath::Cos(A)/Lay)+Across*(FMath::Sin(A)*Lay);
                P.Add(Center+Thickness*Flat*(1.+.22*Fold+.111*FMath::Cos(5*A-U*11)));
                Normals.Add(Normal);
                UV.Emplace(double(s)/Sides,U*1.52+Phase);
                Grain.Emplace(Phase+.47*s/Sides,.18*j+U*1.19);
                Pigment.Emplace(255,255-45*FMath::Max(0.,Fold),255-83*Load*Jaws,255-164*K);
                if(New&&i) {
                    int Q=P.Num()-1-Sides,W=Q+(s+1==Sides?1-Sides:1);
                    Edges.Append({Q,Q+Sides,W,W,Q+Sides,W+Sides});
                }
            }
        }
    }
    if(Review&&Latched>0.) {
        double Advance=0.,Leaders=0.;
        for(int j=0;j<Ribbons;j++) {
            V Tip=V::ZeroVector;
            for(int s=0;s<Sides;s++) Tip+=P[((j+1)*Rings-1)*Sides+s];
            const double Depth=(Tip/Sides-D)|Along;
            Advance+=Depth/Ribbons;
            if(j%3==0) Leaders+=Depth/3.;
        }
        UE_LOG(LogTemp,Display,TEXT("Swallow %.3f phase %.3f throat %.3f"),
            Time,FMath::Frac(double(G.Chew)/FCreature::BitePeriod),G.Gulp);
        UE_LOG(LogTemp,Display,TEXT("Jaw %.3f meal %.3f left %.3f pressure %.3f coverage %.3f depth %.2f mass %.3f tips %.2f"),
            Time,G.GripMass,Portion->Food,Bite,Cover,Advance,Meal->GetMass(),Leaders);
    }
    Bundle.PublishBundle(Skinning,0,Rings,Sides,New);
    // Display the mass transferred by Eat as part of this grip. There
    // is no second rigid body or second source of food. The torn end
    // follows the opening, including when the rest of the meal drops.
    const auto& Cut=G.MouthCut;
    const bool NewCut=Skinning->GetNumSections()<2;
    if(Cut.Taken<=0.f||G.Gulp<=0.f) {
        if(!NewCut&&Skinning->IsMeshSectionVisible(1)) Skinning->SetMeshSectionVisible(1,false);
        return;
    }
    const auto& Meat=LoadScan(TEXT("morsel"))[0];
    const V Span=Cut.Span*FMath::Pow(double(Cut.Taken),1./3.);
    const FQuat JawFrame=G.Hide->GetComponentQuat();
    const V First=JawFrame.RotateVector(Cut.Centre);
    const V Inward=JawFrame.RotateVector(-G.Throat);
    const double Progress=1.-G.Gulp;
    constexpr double RollOver=.54;
    const double Peel=FMath::SmoothStep(.0,RollOver,Progress);
    const double Down=FMath::SmoothStep(RollOver,.99,Progress);
    // The socket tracks the centre of the opening. Carry the cut over
    // the loaded upper edge before it turns down into the throat.
    const V Raise=V::VectorPlaneProject(Up,Inward);
    double UpperLip=0.,Below=Span.GetMax();
    if(Anchored) {
        const auto& HeadPose=G.Hide->GetComponentTransform();
        const V Upper=Raise.GetSafeNormal();
        for(int i:Lip)
            UpperLip=FMath::Max(UpperLip,(HeadPose.TransformPosition(G.Pose[i])-Root-Mouth)|Upper);
        // Use the rolled cut's underside. Its longest dimension can
        // point across the jaw and would lift it clear of the lip.
        const FQuat AtRim=FQuat(Inward,.71)*JawFrame*Cut.Turn;
        const V Lower=AtRim.UnrotateVector(-Upper)*Span;
        Below=0.;
        for(const V& Pt:Meat.P) Below=FMath::Max(Below,Pt|Lower);
    }
    const V CrestPoint=Mouth+Raise*(UpperLip+.81*Below)-Inward*(.48*Span.GetMax());
    const V Midpoint=FMath::Lerp(FMath::Lerp(First,CrestPoint,Peel),Mouth*.37,Down);
    const FQuat Roll=FQuat(Inward,Peel*.71)*JawFrame*Cut.Turn;
    TArray<V> Flesh,SurfaceNormals;
    Flesh.Reserve(Meat.P.Num());SurfaceNormals.Reserve(Meat.P.Num());
    auto Fibres=Meat.Tangents;
    for(int i=0;i<Meat.P.Num();++i) {
        Flesh.Add(Midpoint+Roll.RotateVector(Meat.P[i]*Span));
        SurfaceNormals.Add(Roll.RotateVector((Meat.N[i]/Span).GetSafeNormal()));
    }
    for(auto& Fibre:Fibres) Fibre.TangentX=Roll.RotateVector((Fibre.TangentX*Span).GetSafeNormal());
    if(NewCut) {
        Skinning->CreateMeshSection(1,Flesh,Meat.Index,SurfaceNormals,Meat.UV,Meat.Grain,{},{},{},Fibres,false);
        Skinning->SetMaterial(1,Surface(TEXT("cut")));
    } else {
        Skinning->UpdateMeshSection(1,Flesh,SurfaceNormals,{},{},Fibres);
        if(!Skinning->IsMeshSectionVisible(1)) Skinning->SetMeshSectionVisible(1,true);
    }
}
