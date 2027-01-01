#include "Simulation.h"
#include "LoftMortar.inl"

namespace {
using Point=FVector2D;
// Keep the portion of a convex cell on the near side of a bisector.
// Every cut uses the same plane from both cells, including the outer edge.
TArray<Point> Clip(TArray<Point> Poly,Point Mid,Point Normal)
{
    // Most bisectors lie entirely outside the remaining cell. Return
    // its original storage in that case, keeping the exact plane tests
    // and crossing order for cuts that do reach the polygon.
    if(!Poly.ContainsByPredicate([&](Point P){return ((P-Mid)|Normal)>0.;})) return Poly;
    TArray<Point> Out;
    Out.Reserve(Poly.Num()+1);
    Point A=Poly.Last();
    double Before=(A-Mid)|Normal;
    for(Point B:Poly) {
        double After=(B-Mid)|Normal;
        if((Before<0&&After>0)||(Before>0&&After<0))
            Out.Add(FMath::Lerp(A,B,Before/(Before-After)));
        if(After<=0) Out.Add(B);
        A=B;Before=After;
    }
    return Out;
}
}

double FPart::Area() const
{
    if(Outline.IsEmpty()) return Size.Y*Size.Z;
    double Twice=0;
    for(int i=0;i<Outline.Num();i++) Twice+=Outline[i]^Outline[(i+1)%Outline.Num()];
    return FMath::Abs(Twice)*.5*Size.Y*Size.Z;
}

TArray<FPart> FPart::Divide(int Across,int Rise,FRandomStream& Noise,const FHitResult* Hit) const
{
    TArray<Point> Sites;
    for(int y=0;y<Rise;y++) for(int x=0;x<Across;x++)
        Sites.Emplace((x+Noise.FRandRange(.05,.95))*Size.Y/Across,(y+Noise.FRandRange(.05,.95))*Size.Z/Rise);
    if(!Hit&&Kind==Loose&&Glazing()&&Outline.Num()>=3&&((Across==1)!=(Rise==1))) {
        // A secondary crack crosses the remaining band between radial
        // cuts. Keep the same longitudinal spacing and random draws, but
        // measure across the actual glass at each site, not its box.
        const int Along=Across>1?0:1,AcrossBand=1-Along;
        const Point Span(Size.Y,Size.Z);
        for(Point& Seed:Sites) {
            double Low=DBL_MAX,High=-DBL_MAX;
            Point A=Outline.Last()*Span;
            for(Point B:Outline) {
                B*=Span;
                if((A[Along]<Seed[Along])!=(B[Along]<Seed[Along])) {
                    const double T=(Seed[Along]-A[Along])/(B[Along]-A[Along]);
                    const double Edge=FMath::Lerp(A[AcrossBand],B[AcrossBand],T);
                    Low=FMath::Min(Low,Edge);
                    High=FMath::Max(High,Edge);
                }
                A=B;
            }
            if(High>Low) Seed[AcrossBand]=FMath::Lerp(Low,High,Seed[AcrossBand]/Span[AcrossBand]);
        }
    }
    if(Hit&&Sites.Num()>1) {
        const V Local=Angle.UnrotateVector(Hit->ImpactPoint-Center);
        const Point Contact(FMath::Clamp(Size.Y*.5+Local.Y,0.,Size.Y),
                            FMath::Clamp(Size.Z*.5+Local.Z,0.,Size.Z));
        // Focus the existing seeds around the point of compression.
        // Leave the far end of the slab in larger, connected sections.
        Sites.Sort([&](Point A,Point B){return (A-Contact).SizeSquared()<(B-Contact).SizeSquared();});
        Sites[0]=Contact;
        for(int i=1;i<Sites.Num();i++) {
            const Point Delta=Sites[i]-Contact;
            const double Width=FMath::Min(Size.Y/Across,Size.Z/Rise);
            const double Near=FMath::SmoothStep(.67,2.38,Delta.Size()/Width);
            Sites[i]=Contact+Delta*(.38+.62*Near);
        }
    }
    return Cells(Sites);
}

// A long beam fails more easily in bending than a short block of equal
// thickness. Repeated impacts release the remaining pieces independently.
double FPart::BreakingSpeed() const
{
    // A slab has the same bending resistance on its last bearing
    // and after release. Full slabs use world-up thickness until cut.
    auto PlateLimit=[](double Length){return FMath::Clamp(146000./Length,312.,553.);};
    if(Kind==FallingSpan&&Deck()) return PlateLimit(FMath::Max(Size.Y,Outline.IsEmpty()?Size.X:Size.Z));
    if(Kind!=Loose||Outline.Num()<3||RollingDoor()) return DBL_MAX;
    const double Span=FMath::Max(Size.Y,Size.Z);
    // A clipped patch of the facade atlas can describe just one
    // brick, with no remaining joints. Only a compound frame can
    // separate into its members on impact.
    if(HasWindows()) {
        TArray<FPart> Openings;
        const auto Frame=WindowFrame(&Openings);
        if(Frame.Num()<2) return DBL_MAX;
        // The opening removes bearing area. A narrow jamb has less
        // mortar to shear than an uninterrupted wall of the same span.
        double SolidArea=0.;
        for(const auto& Member:Frame) SolidArea+=Member.Area();
        // Below the size of one short course the glass outline no
        // longer defines a beam. Use the same minimum section as the
        // detached brickwork below. The shard keeps its exact hull.
        if(SolidArea<=10140.) return DBL_MAX;
        // A crack through an opening only needs to break the head and
        // sill. The mass in an adjacent pier does not strengthen that
        // web. A partial cut at the tip of a shard has less leverage.
        double Section=SolidArea/Area();
        const V Across=Angle.RotateVector(V::RightVector);
        for(const auto& Opening:Openings) {
            const double Width=FMath::SmoothStep(.04,.153,Opening.Size.Y/Size.Y);
            // Once the crack has passed through a window, that window
            // becomes a notch on the edge. The detached half has no
            // opposite pier to pull the head and sill apart a second time.
            const double Offset=FMath::Abs((Opening.Center-Center)|Across);
            const double Jamb=.5*(Size.Y-Opening.Size.Y)-Offset;
            const double Bearing=FMath::SmoothStep(0.,.154,Jamb/Size.Y);
            Section=FMath::Min(Section,1.-Bearing*Width*Opening.Size.Z/Size.Z);
        }
        // Short runs have the same bending limit as their parent brick.
        // A surviving aperture still reduces the load-bearing section.
        return FMath::Clamp(154000./Span,238.,714.)*FMath::Sqrt(FMath::Max(.16,Section));
    }
    // The frontage atlas covers both the glazing and its thick
    // masonry surround. Only the thin panes fail like glass.
    if(Glazing()) return 605.;
    if(Finish.EndsWith(TEXT("_pane"))) {
        if(Span>138.&&Area()>7700.) return FMath::Clamp(115000./Span,312.,553.);
    }
    if((Finish==TEXT("cement")||ShopInfill())&&Size.X<30&&Area()>32400.)
        return PlateLimit(Span);
    // The long direction may be horizontal along a lintel or vertical
    // through a pier. Both can split when they strike a rigid object.
    if((Brickwork()||Finish==TEXT("ph_edge"))&&Span>94.&&Area()>6350.) {
        // A 1.8 metre section can still weigh more than a tonne.
        // Losing the long lever makes the short section stronger,
        // but the remaining mortar joints can still open on impact.
        const double ShortWeb=FMath::SmoothStep(0.,132.,226.-Span);
        return FMath::Clamp(162000./Span,348.,714.+218.*ShortWeb);
    }
    return DBL_MAX;
}

// Gameplay calibration, in joules per square centimetre of load-bearing
// section. Sub-yield impacts cause much less fatigue than a single blow
// carrying the same total work. A glancing scrape mostly misses the core.
double FPart::SupportDamage(V Velocity,V Normal,double Mass,const FStreetTuning& Settings) const
{
    const double Section=Kind==Post?Size.Y*FMath::Min(Size.X,Size.Z):Size.X*Size.Y;
    const double Capacity=Section*(Kind==Post?Settings.BeamStrength:Settings.ColumnStrength);
    const double NormalSpeed=Velocity|Normal;
    const double Energy=.00005*Mass*(.12*Velocity.SizeSquared()+.88*NormalSpeed*NormalSpeed);
    return FMath::Pow(Energy/FMath::Max(1.,Capacity),2.4);
}

// Crack places its second seed towards the mean of the surviving
// vertices. The bisector runs across this direction on a rim hit.
static Point CrackMiddle(TConstArrayView<Point> Rim,Point Bounds)
{
    Point Mid(0,0);
    for(Point Corner:Rim) Mid+=Corner*Bounds;
    return Mid/Rim.Num();
}

// The same joint can meet a column, the floor and another sliding
// plate in successive physics steps. Retain the lost work in Wear,
// which is already saved with the piece. Settling cannot add damage.
bool FPart::Bend(V Arm,V Normal,double Stop)
{
    if(BendLimit==DBL_MAX||Stop<Endurance()) return false;
    const double Span=FMath::Max(Size.Y,Size.Z);
    const double Lever=FMath::Min(1.,(Arm^Normal).Size()*2./Span);
    const double Fraction=Stop/BendLimit;
    double Work=(FMath::Square(Fraction)-.46*.46)/(1.-.46*.46);
    const double SheetKg=Glazing()&&Outline.Num()>=3?Kilograms():0.;
    if(SheetKg>=MinSplitMass) {
        // The incident work scales with mass. Opening a seam costs
        // work per cm. Compare with bisecting the smallest rigid
        // square sheet. A strip can still snap across its short edge.
        const Point Bounds(Size.Y,Size.Z);
        const Point Load=Bounds*.5+Point(Arm.Y,Arm.Z)-CrackMiddle(Outline,Bounds);
        if(Load.SizeSquared()>100.) {
            double Low=DBL_MAX,High=-DBL_MAX;
            for(Point Corner:Outline) {
                const double Cross=Load^(Corner*Bounds);
                Low=FMath::Min(Low,Cross);
                High=FMath::Max(High,Cross);
            }
            const double Width=(High-Low)/Load.Size();
            const double Reference=FMath::Sqrt(Area()*SheetKg/MinSplitMass);
            if(Width>Reference) Work*=Reference/Width;
        }
    }
    Wear=FMath::Min(1.f,Wear+float(Work*(1.+Lever*Lever*.89)));
    return Wear>=1.f;
}

static void KeepCell(const FPart& Parent,TArray<Point> Cell,TArray<FPart>& Pieces);

// WindowFrame clips a convex patch into horizontal
// bands. A connected patch shares an edge between
// bands, never just a point on the corner of the glass.
static bool JoinedWindow(TConstArrayView<FPart> Material,Rot Angle)
{
    TArray<int,TInlineAllocator<10>> Groups;
    for(int i=0;i<Material.Num();i++) {
        Groups.Add(i);
        const auto& A=Material[i];
        for(int j=0;j<i;j++) {
            const auto& B=Material[j];
            const V Delta=Angle.UnrotateVector(B.Center-A.Center);
            if(FMath::Abs(FMath::Abs(Delta.Z)-.5*(A.Size.Z+B.Size.Z))>.01) continue;
            const double Side=Delta.Z>0.?1.:0.;
            double Left=-DBL_MAX,Right=DBL_MAX;
            auto Edge=[&](const FPart& Cell,double Height,double Offset) {
                double L=DBL_MAX,R=-DBL_MAX;
                for(auto Q:Cell.Outline) if(FMath::Abs(Q.Y-Height)<.00001) {
                    const double X=Offset+(Q.X-.5)*Cell.Size.Y;
                    L=FMath::Min(L,X); R=FMath::Max(R,X);
                }
                Left=FMath::Max(Left,L); Right=FMath::Min(Right,R);
            };
            Edge(A,Side,0.); Edge(B,1.-Side,Delta.Y);
            if(Right-Left<=.01) continue;
            const int Old=Groups[j];
            for(int& Group:Groups) if(Group==Old) Group=Groups[i];
        }
    }
    return !Groups.ContainsByPredicate([&](int G){return G!=Groups[0];});
}

TArray<FPart> FPart::Crack(V Hit,double Stop,const FStreetTuning& Settings,FRandomStream& Noise,V Reaction) const
{
    // Use the same strength for the extent of the fracture as for
    // initiation. Only the crack pattern uses this equivalent speed.
    // Impulses and ejected fragments retain the real stopping speed.
    const double Speed=Stop/Settings.BendScale(*this);
    if(HasWindows()) {
        TArray<FPart> Openings;
        auto Border=WindowFrame(&Openings);
        if(Border.Num()<2) return {};
        // A short surround can still carry a full opening. Check that
        // all four sides have a course of masonry inside the true rim.
        // On a clipped corner the aperture's box touches a cut edge,
        // even if the remaining panel still spans several atlas bays.
        const Point Span(Size.Y,Size.Z);
        const double Bearing=CourseHeight();
        const double LoadY=Angle.UnrotateVector(Hit-Center).Y;
        double Nearest=DBL_MAX;
        Point Mid(0.,0.),Half(0.,0.);
        for(const auto& Pane:Openings) {
            const V D=Angle.UnrotateVector(Pane.Center-Center);
            const double Gap=FMath::Abs(LoadY-D.Y);
            if(Gap>=Nearest||Pane.Size.Y<=2.*Bearing||Pane.Size.Z<=2.*Bearing) continue;
            const Point At=Span*.5+Point(D.Y,D.Z);
            const Point Extent=Point(Pane.Size.Y,Pane.Size.Z)*.5;
            bool Entire=true;
            Point Prev=Outline.Last()*Span;
            for(Point Q:Outline) {
                Q*=Span;
                const Point Edge=Q-Prev;
                const double Reach=FMath::Abs(Edge.X)*Extent.Y+FMath::Abs(Edge.Y)*Extent.X;
                if(FMath::Abs(Edge^(At-Prev))<Reach+Bearing*Edge.Size()) {Entire=false;break;}
                Prev=Q;
            }
            if(Entire) {Nearest=Gap;Mid=At;Half=Extent;}
        }
        // Keep the diagonal inside the aperture where it meets the
        // lintel and sill. It cannot graze a jamb and detach a sliver.
        if(Nearest<DBL_MAX&&Speed<BreakingSpeed()*1.53) {
            const double Slope=FMath::Min(Noise.FRandRange(.61,1.31)*2.*Half.X/Size.Z,(Half.X-Bearing)/Half.Y);
            const Point Normal(1.,LoadY<0.?-Slope:Slope);
            TArray<Point> Domain;
            for(Point Corner:Outline) Domain.Add(Corner*Point(Size.Y,Size.Z));
            TArray<FPart> Split;
            KeepCell(*this,Clip(Domain,Mid,Normal),Split);
            KeepCell(*this,Clip(MoveTemp(Domain),Mid,-Normal),Split);
            if(Split.Num()==2) {
                bool Bonded=true;
                for(auto& Piece:Split) {
                    auto Members=Piece.WindowFrame();
                    if(Members.Num()<2||!JoinedWindow(Members,Angle)) Bonded=false;
                }
                if(Bonded) return Split;
            }
        }
        // A hard blow sends cracks out from the loaded corners. The
        // collision hulls that surround the openings are not the debris.
        // Generate a crack network across their bonds in facade space.
        // Seed inside actual masonry, including irregular surviving lips.
        // A clipped jamb still breaks across its bonds. Returning the
        // boxes used for collision would expose horizontal courses
        // even at a glancing strike into the end of a sill.
        {
            const V Contact=Angle.UnrotateVector(Hit-Center);
            const Point Load(Contact.Y,Contact.Z);
            TArray<Point> Nuclei;
            for(const auto& Stone:Border) {
                const V D=Angle.UnrotateVector(Stone.Center-Center);
                Point Centre(0,0),Near(0,0);
                double Best=DBL_MAX;
                // The load reaches the nearest point of the edge, which
                // can be several metres from either end of a sill.
                const Point Extent(Stone.Size.Y,Stone.Size.Z);
                const Point Origin=Point(D.Y,D.Z)-.5*Extent;
                Point Prev=Origin+Stone.Outline.Last()*Extent;
                bool Inside=true;
                for(auto Corner:Stone.Outline) {
                    const Point Q=Origin+Corner*Extent;
                    Centre+=Q;
                    const Point Edge=Q-Prev;
                    Inside&=(Edge^(Load-Prev))>=0.;
                    const double T=FMath::Clamp(((Load-Prev)|Edge)/FMath::Max(.0001,Edge.SizeSquared()),.0,1.);
                    const Point Local=Prev+T*Edge;
                    const double Distance=(Local-Load).SizeSquared();
                    if(Distance<Best) {Best=Distance;Near=Local;}
                    Prev=Q;
                }
                Centre/=Stone.Outline.Num();
                if(Inside) Near=Load;
                Nuclei.Add(Point(Size.Y,Size.Z)*.5+FMath::Lerp(Centre,Near,Noise.FRandRange(.085,.45)));
            }
            auto Broken=Cells(Nuclei);
            if(Broken.Num()==Border.Num()) {
                // A Voronoi boundary can cross an empty aperture twice.
                // Keep the head and sill separate if no jamb joins them.
                TArray<FPart> Fragments;
                for(auto& Piece:Broken) {
                    auto Material=Piece.WindowFrame();
                    if(Material.IsEmpty()) return Border;
                    if(Material.Num()==1) {
                        Fragments.Add(MoveTemp(Material[0]));
                        continue;
                    }
                    // WindowFrame uses helper planes across the full
                    // facade at the height of every sill and lintel.
                    // If the cut missed the void, remove those internal
                    // seams before any second impact can use them.
                    double AreaLeft=0.;
                    for(const auto& Member:Material) AreaLeft+=Member.Area();
                    if(FMath::Abs(Piece.Area()-AreaLeft)<.001) {
                        Piece.Facing=Piece.Finish;
                        Piece.Finish=Material[0].Finish;
                        Piece.GlazedBays=0;
                        Fragments.Add(MoveTemp(Piece));
                        continue;
                    }
                    if(!JoinedWindow(Material,Angle))
                        Fragments.Append(MoveTemp(Material));
                    else Fragments.Add(MoveTemp(Piece));
                }
                return Fragments;
            }
        }
        return Border;
    }
    // A chipped window already has a fracture origin. A later impact
    // releases those cells, but still supplies its own point of impulse.
    const bool Scored=Kind==Wall&&Finish==TEXT("sash")&&!Scars.IsEmpty();
    const V Local=Scored?Scars[0].Local:Angle.UnrotateVector(Hit-Center);
    const Point Bounds(Size.Y,Size.Z);
    const Point Origin=Bounds*.5;
    const Point At=Origin+Point(Local.Y,Local.Z);
    // One point at contact, others around the surviving area. This releases
    // a small corner on a glancing blow and several splinters on a hard one.
    const Point Mid=CrackMiddle(Outline,Bounds);
    if(Kind==Wall&&Finish==TEXT("sash")) {
        // Radial fractures end at the actual rebate. An irregular inner
        // ring lets the point of contact break free of the longer wedges.
        // Leave slivers on their neighbour so the 80 g body minimum
        // cannot add mass to a strike near a corner.
        FPart Free=*this;
        Free.Kind=Loose;
        Free.Wear=0.f;
        Free.Scars.Reset();
        FRandomStream Fixed(GetTypeHash(Size)^GetTypeHash(UV.ToFColor(false)));
        auto& Pattern=Scored?Fixed:Noise;
        constexpr double MinArea=.08/(.9*.00245);
        TArray<Point,TInlineAllocator<8>> Ends;
        double Bias=0.;
        Point Prev=Outline.Last()*Bounds;
        for(Point Q:Outline) {
            const Point Next=Q*Bounds;
            const double Full=.5*((Prev-Mid)^(Next-Mid));
            const double Here=.5*((Prev-At)^(Next-At));
            const double Safe=FMath::Max(MinArea,1.5*(Next-Prev).Size());
            if(Full<=Safe) return {Free};
            if(Here<Safe) Bias=FMath::Max(Bias,(Safe-Here)/(Full-Here));
            Ends.Add(Next);
            Prev=Next;
        }
        const Point Punch=FMath::Lerp(At,Mid,Bias);
        while(Ends.Num()<7) {
            double Largest=MinArea*2.6;
            int Cut=INDEX_NONE;
            for(int i=0;i<Ends.Num();++i) {
                const double Sector=.5*((Ends[i]-Punch)^(Ends[(i+1)%Ends.Num()]-Punch));
                if(Sector>Largest) {Largest=Sector;Cut=i;}
            }
            if(Cut==INDEX_NONE) break;
            const Point Break=FMath::Lerp(Ends[Cut],Ends[(Cut+1)%Ends.Num()],Pattern.FRandRange(.39,.61));
            Ends.Insert(Break,Cut+1);
        }
        TArray<Point,TInlineAllocator<8>> Ring;
        // Partition the area of each sector. Its inner triangle takes
        // the product of the two ray fractions. Using an area fraction
        // directly as distance left up to 95% hanging from the rebate.
        for(Point Q:Ends) {
            const double Share=Pattern.FRandRange(.23,.44);
            Ring.Add(FMath::Lerp(Punch,Q,FMath::Sqrt(Share)));
        }
        TArray<FPart> Glass;
        for(int i=0;i<Ends.Num();++i) {
            const int j=(i+1)%Ends.Num();
            const double Sector=.5*((Ends[i]-Punch)^(Ends[j]-Punch));
            const double Inner=.5*((Ring[i]-Punch)^(Ring[j]-Punch));
            const int FirstWedge=Glass.Num();
            if(Inner>=MinArea&&Sector-Inner>=MinArea&&Glass.Num()+Ends.Num()-i<15) {
                KeepCell(Free,{Punch,Ring[i],Ring[j]},Glass);
                KeepCell(Free,{Ring[i],Ends[i],Ends[j],Ring[j]},Glass);
            } else KeepCell(Free,{Punch,Ends[i],Ends[j]},Glass);
            // The primary fracture runs from the punch to the rebate.
            // KeepCell preserves both rays in the centre and rim wedges.
            for(int k=FirstWedge;k<Glass.Num();++k) Glass[k].TornEdges={0,2};
        }
        return Glass;
    }
    // A compact remnant has too little material for radial cells.
    // Bisect across its longest span and bias the crack toward the
    // contact. Keep at least 2 kg on either side, or the minimum
    // rigid mass would manufacture material at every subsequent cut.
    if(Kind==Loose&&Masonry()&&!HasBondedPair()) {
        const double Mass=Kilograms();
        if(Mass<MinSplitMass) return {};
        Point Span(0.,0.);
        for(Point A:Outline) for(Point B:Outline) {
            const Point Edge=(B-A)*Bounds;
            if(Edge.SizeSquared()>Span.SizeSquared()) Span=Edge;
        }
        const Point Direction=Span.GetSafeNormal();
        const Point Axis=Direction+Point(-Direction.Y,Direction.X)*Noise.FRandRange(-.21,.21);
        double Low=DBL_MAX,High=-DBL_MAX;
        TArray<Point> Face;
        for(Point Corner:Outline) {
            Point X=Corner*Bounds;
            Face.Add(X);
            Low=FMath::Min(Low,X|Axis);
            High=FMath::Max(High,X|Axis);
        }
        double Offset=FMath::Clamp(FMath::Lerp(Mid,At,.32)|Axis,Low,High);
        const double MinFaceArea=2.01*Area()/Mass;
        for(int Iteration=0;Iteration<12;++Iteration) {
            const Point Seat=Axis*(Offset/Axis.SizeSquared());
            TArray<FPart> Chips;
            KeepCell(*this,Clip(Face,Seat,Axis),Chips);
            const double Left=Chips.IsEmpty()?0.:Chips[0].Area();
            if(Left<MinFaceArea) Low=Offset;
            else if(Area()-Left<MinFaceArea) High=Offset;
            else {
                KeepCell(*this,Clip(MoveTemp(Face),Seat,-Axis),Chips);
                return Chips;
            }
            Offset=.5*(Low+High);
        }
        return {};
    }
    TArray<Point> Seeds;
    Seeds.Add(FMath::Lerp(At,Mid,.055));
    if((At-Mid).SizeSquared()>100.) Seeds.Add(FMath::Lerp(At,Mid,Noise.FRandRange(.42,.73)));
    // The energy to open a second crack comes from the same
    // impact. A glancing blow can shed a single corner and leave
    // a substantial plate intact for the next blow.
    const double Strength=BreakingSpeed();
    const double Excess=Strength<DBL_MAX?Speed/Strength:Speed/460.;
    int Count=Excess<1.53?2:Speed>823.&&Area()>94500.?5:Speed>623.&&Area()>51400.?4:3;
    while(Seeds.Num()<Count) {
        double Furthest=-1;
        Point Best=Mid;
        for(auto Corner:Outline) {
            Point Edge=Corner*Bounds;
            double Distance=DBL_MAX;
            for(Point CenterPoint:Seeds) Distance=FMath::Min(Distance,(Edge-CenterPoint).SizeSquared());
            if(Distance>Furthest) {Furthest=Distance; Best=Edge;}
        }
        Seeds.Add(FMath::Lerp(Best,Mid,Noise.FRandRange(.25,.68)));
    }
    // The thin concrete plates admitted by BreakingSpeed can also bend
    // on a second landing. Locate the existing cut with the same lever
    // as a free pane. The joint count and fracture threshold are fixed.
    const bool ConcretePlate=Strength<DBL_MAX&&(Finish==TEXT("cement")||ShopInfill());
    if(Kind==Loose&&(Glazing()||ConcretePlate)&&Seeds.Num()==2&&!Reaction.IsZero()) {
        // A free strip stopped transversely at one end bends hardest a third
        // of the way along it (the inertial load varies as 4 - 6x/L).
        // Estimate that section from the area centroid of the actual wedge.
        // Keep the local chip for an axial blow. Move the bisector according
        // to the transverse work and how far the hit lies out on the rim.
        const V Offset=Angle.UnrotateVector(MassCenter()-Center);
        const Point Hub=Origin+Point(Offset.Y,Offset.Z);
        const V Tip=Angle.UnrotateVector(ClosestOnPrism(Hit)-Center);
        const Point Arm=Origin+Point(Tip.Y,Tip.Z)-Hub;
        double Reach=0.;
        for(Point Q:Outline) Reach=FMath::Max(Reach,Arm|(Q*Bounds-Hub));
        const V Load=Angle.UnrotateVector(Reaction);
        const double BendShare=FMath::Min(1.,(V(0.,Arm.X,Arm.Y)^Load).SizeSquared()/FMath::Max(1.,Reach));
        const Point Shift=(Hub+Arm/3.-(Seeds[0]+Seeds[1])*.5)*BendShare;
        for(Point& Seed:Seeds) Seed+=Shift;
    }
    auto Sections=Cells(Seeds);
    // A second blow cannot turn the tip of a shard into another
    // minimum-mass rigid body. Leave an undersized tip attached.
    if(Glazing()) for(const auto& Chip:Sections)
        if(Chip.Kilograms()<=.08) return {};
    return Sections;
}

static void KeepCell(const FPart& Parent,TArray<Point> Cell,TArray<FPart>& Pieces);

// The pressure that opens a mortar joint also drives the two leaves apart.
static double MortarPressure(double Radius)
{
    return 1.-.52*FMath::SmoothStep(6.,66.,Radius);
}

// Cut the outside wythe on mortar measured in the original albedo.
// Coordinates in the scan increase down and left on the wall. The
// backing retains its own cracks, so intact masonry can span a joint.
static TArray<FPart> StripCourses(const FPart& Face,V Hit,int Copies,double Severity,FRandomStream& Noise)
{
    using namespace LoftMortar;
    // The backing bonds perpendicular to the outer wythe. After a
    // diagonal shear the thicker courses stay in contiguous clusters.
    const bool Backing=Face.Facing.IsEmpty();
    const double HeadFailure=Backing?.18+.42*Severity:.60+.36*Severity;
    const double BedFailure=Backing?.14+.48*Severity:.54+.42*Severity;
    if(Copies<=0||Face.UV.R<=0.||Face.UV.G<=0.) return {};
    TArray<Point> Rest;
    for(Point P:Face.Outline) Rest.Emplace(P.X*Face.Size.Y,P.Y*Face.Size.Z);
    TArray<FPart> Result;
    // Do not turn a clipped corner into a new minimum-mass rigid
    // body. Carry the sliver forward in the same bonded course.
    const double MinArea=FMath::Max(Face.Area()*2.01/Face.Kilograms(),
        Backing?2.*22.*Face.CourseHeight():0.);
    const V Local=Face.Angle.UnrotateVector(Hit-Face.Center);
    const Point Contact(Local.Y+.5*Face.Size.Y,Local.Z+.5*Face.Size.Z);
    auto Split=[&](TArray<Point>& Poly,Point Plane,Point Axis,double HeadDraw=0.) {
        auto Slice=Clip(Poly,Plane,Axis);
        auto Tail=Clip(Poly,Plane,-Axis);
        auto Area=[](const TArray<Point>& Ring) {
            double Sum=0.;
            for(int i=0;i<Ring.Num();i++) Sum+=Ring[i]^Ring[(i+1)%Ring.Num()];
            return FMath::Abs(Sum)*.5;
        };
        if(Area(Slice)<MinArea||Area(Tail)<MinArea) return TArray<Point>{};
        if(!Backing&&HeadDraw>0.) {
            // Use the nearest point of this finite head joint. Opening
            // work falls with the square of the local impulse. Keep
            // the same strength draw, bed cuts and backing fracture.
            double Low=DBL_MAX,High=-DBL_MAX;
            for(auto Q:Slice) if(FMath::Abs(Q.X-Plane.X)<.001) {
                Low=FMath::Min(Low,Q.Y);
                High=FMath::Max(High,Q.Y);
            }
            if(High<=Low) return TArray<Point>{};
            const Point Near(Plane.X,FMath::Clamp(Contact.Y,Low,High));
            if(HeadDraw>HeadFailure*FMath::Square(MortarPressure((Near-Contact).Size()))) return TArray<Point>{};
        }
        Poly=MoveTemp(Tail);
        return Slice;
    };
    auto BreakRow=[&](TArray<Point> Row,int Index) {
        // Different courses stop at different head joints. A strong
        // blow opens more of the bed and leaves fewer bonded pairs.
        for(int h=Courses[Index].First;h<Courses[Index+1].First;++h) {
            const double X=Face.Size.Y*((1.-(Heads[h]+.5)/Width-Face.UV.B)/Face.UV.R);
            if(X<=0.||X>=Face.Size.Y) continue;
            const double Draw=Noise.FRand();
            if(Draw>HeadFailure) continue;
            auto Stone=Split(Row,Point(X,0.),Point(-1.,0.),Draw);
            if(!Stone.IsEmpty()) KeepCell(Face,MoveTemp(Stone),Result);
        }
        KeepCell(Face,MoveTemp(Row),Result);
    };
    const double Top=Face.UV.A*Copies*Height,Bottom=Top+Face.UV.G*Copies*Height;
    int Last=0;
    for(int Tile=FMath::FloorToInt(Top/Height)-1;Tile*Height<=Bottom;++Tile) {
        for(int i=0;i+1<int(UE_ARRAY_COUNT(Courses));i++) {
            const double Start=Tile*Height+Courses[i].Top+.5,End=Tile*Height+Courses[i+1].Top+.5;
            if(End<=Top||Start>=Bottom) continue;
            Last=i;
            if(End>=Bottom||Noise.FRand()>BedFailure) continue;
            const double Z=(Bottom-End)*Face.Size.Z/(Bottom-Top);
            auto Row=Split(Rest,Point(0.,Z),Point(0.,-1.));
            if(!Row.IsEmpty()) BreakRow(MoveTemp(Row),i);
        }
    }
    BreakRow(MoveTemp(Rest),Last);
    return Result;
}

// A front strike can separate a wythe of fired brick from the rubble
// behind it. The two parts fill the old thickness exactly. Only the fired
// face retains the facade scan. The backing breaks under a separate load.
TArray<FPart> FPart::CrushWall(V Hit,double Arrest,const FStreetTuning& Settings,FRandomStream& Noise,V Reaction) const
{
    const V Out=Angle.Vector();
    if(Finish!=TEXT("brick")||Facing.IsEmpty()||Size.X<28.||Area()<2480.||
       Arrest<Settings.FacingRelease||((Hit-Center)|Out)<Size.X*.23)
        return Crack(Hit,Arrest,Settings,Noise,Reaction);
    // Separating both leaves across the entire piece requires enough
    // pressure at the farthest corner too. Otherwise the first crack
    // crosses the wall. The loaded end can still shed its own facing
    // with the work left after that cut.
    const V LocalHit=Angle.UnrotateVector(Hit-Center);
    const Point Contact(LocalHit.Y,LocalHit.Z);
    const Point Span(Size.Y,Size.Z);
    double Radius2=0.;
    for(Point Corner:Outline) {
        const Point Offset=(Corner-Point(.5,.5))*Span-Contact;
        Radius2=FMath::Max(Radius2,Offset.SizeSquared());
    }
    if(Arrest*MortarPressure(FMath::Sqrt(Radius2))<Settings.FacingRelease)
        return Crack(Hit,Arrest,Settings,Noise,Reaction);
    FPart SkinLayer=*this,Back=*this;
    SkinLayer.Size.X=FMath::Min(11.5,Size.X*.31);
    Back.Size.X-=SkinLayer.Size.X;
    SkinLayer.Center+=Out*(Back.Size.X*.5);
    Back.Center-=Out*(SkinLayer.Size.X*.5);
    Back.Facing.Reset();
    // Bed joints are closer than head joints. A cluster spans several
    // courses. Avoid rows of identical physical pieces even at high load.
    const double Rows=112.*FCString::Atoi(*Facing.Right(1))*UV.G;
    const double Bricks=70.*UV.R;
    const double Severity=FMath::SmoothStep(double(Settings.FacingRelease),double(Settings.FacingRelease)+1160.,Arrest);
    int W=FMath::Clamp(FMath::RoundToInt(Bricks/(2.8-Severity)),1,4);
    int H=FMath::Clamp(FMath::RoundToInt(Rows/(5.7-2.*Severity)),1,4);
    TArray<FPart> Chunks;
    // A clipped corner can produce a sliver below the rigid body mass
    // floor. Keep it bonded by removing a split instead of creating mass.
    auto Complete=[](const FPart& Layer,const TArray<FPart>& Pieces) {
        double Mass=0.;
        for(auto& Piece:Pieces) Mass+=Piece.Kilograms();
        return FMath::Abs(Layer.Kilograms()-Mass)<.001;
    };
    const int Copies=Facing.StartsWith(TEXT("loft"))?FCString::Atoi(*Facing.Right(1)):0;
    if(Copies>0) {
        Chunks=StripCourses(SkinLayer,Hit,Copies,Severity,Noise);
        if(!Complete(SkinLayer,Chunks)) Chunks.Reset();
    }
    while(Chunks.IsEmpty()&&W*H>1) {
        Chunks=SkinLayer.Divide(W,H,Noise);
        if(Complete(SkinLayer,Chunks)) break;
        Chunks.Reset();
        if(W>H) --W;else --H;
    }
    if(Chunks.IsEmpty()) Chunks.Add(SkinLayer);
    auto Core=Back.Crack(Hit,Arrest,Settings,Noise);
    if(!Complete(Back,Core)) Core={Back};
    // A thick inner leaf struck at close range can wedge as two large
    // plates. Propagate its shear into the weaker bed and head joints.
    // These are the same texel positions as on the outside of the wall.
    // All the fragments still share one release impulse and energy cap.
    for(auto& Section:Core) {
        if(Copies>0&&Severity>.0&&Section.HasBondedPair()) {
            auto Stones=StripCourses(Section,Hit,Copies,Severity,Noise);
            if(Stones.Num()>1&&Complete(Section,Stones)) {
                Chunks.Append(MoveTemp(Stones));
                continue;
            }
        }
        Chunks.Add(MoveTemp(Section));
    }
    return Chunks;
}

// Crushed mortar packs into the rough edge of the detached stone.
// Clip the actual fracture planes in centimetres, keeping the scan
// coordinates, centre and mass. Rendering, collision and later cuts
// read the same polygon. Limit compression on thin splinters.
void FPart::CompactJoint(double Depth)
{
    if(Depth<=0.||Outline.Num()<3) return;
    const Point Span(Size.Y,Size.Z);
    const double Original=Area(),Kg=Kilograms();
    TArray<Point> Border;
    double Length=0.,Signed=0.;
    for(int i=0;i<Outline.Num();i++) {
        const Point A=Outline[i]*Span,B=Outline[(i+1)%Outline.Num()]*Span;
        Border.Add(A);
        Length+=(B-A).Size();
        Signed+=A^B;
    }
    if(Length<.01||Original<1.) return;
    const double Inset=FMath::Min(Depth,.108*Original/Length);
    for(int i=0;i<Outline.Num();i++) {
        const Point A=Outline[i]*Span,B=Outline[(i+1)%Outline.Num()]*Span;
        const Point Out=Point(B.Y-A.Y,A.X-B.X).GetSafeNormal()*FMath::Sign(Signed);
        Border=Clip(MoveTemp(Border),A-Out*Inset,Out);
        if(Border.Num()<3) return;
    }
    for(auto& Pt:Border) Pt/=Span;
    Outline=MoveTemp(Border);
    TornEdges.Reset();
    BulkDensity=Kg/(Area()*Size.X);
}

// Signed edge integrals of 1, y, z, y², z² and yz over the cut.
// Optional second moments are expectations about the polygon origin.
static double FaceCentroid(TConstArrayView<Point> Patch,Point& Mid,V* Second=nullptr)
{
    Point Moment(0.,0.);
    double Twice=0.;
    V Squares=V::ZeroVector;
    for(int i=0;i<Patch.Num();i++) {
        const Point A=Patch[i],B=Patch[(i+1)%Patch.Num()];
        const double Cross=A^B;
        Twice+=Cross;
        Moment+=(A+B)*Cross;
        if(Second) {
            const Point Q=A*A+A*B+B*B;
            Squares+=V(Q.X,Q.Y,A.X*A.Y+B.X*B.Y+.5*(A.X*B.Y+B.X*A.Y))*Cross;
        }
    }
    if(FMath::Abs(Twice)<1.e-12) return 0.;
    Mid=Moment/(3.*Twice);
    if(Second) *Second=Squares/(6.*Twice);
    return FMath::Abs(Twice)*.5;
}

// Integrate the same prisms as the collision body, including open
// windows and recessed panes. Accumulate in the piece's local frame.
FFragmentMass::FFragmentMass(const FPart& Piece)
{
    double Volume=0.;
    V Sum=V::ZeroVector,Diags=V::ZeroVector,Pairs=V::ZeroVector;
    auto Products=[](V D) {return V(D.X*D.Y,D.X*D.Z,D.Y*D.Z);};
    auto Prism=[&](const FPart& P) {
        Point Mid(.5,.5);
        V Second(1./3.,1./3.,.25);
        const double Area=P.Outline.IsEmpty()?1.:FaceCentroid(P.Outline,Mid,&Second);
        const double W=Area*P.Size.X*P.Size.Y*P.Size.Z;
        const V D=Piece.Angle.UnrotateVector(P.Center-Piece.Center)+
            V(0.,Mid.X-.5,Mid.Y-.5)*P.Size;
        Volume+=W;
        Sum+=D*W;
        Diags+=(D*D+P.Size*P.Size*V(1./12.,Second.X-Mid.X*Mid.X,Second.Y-Mid.Y*Mid.Y))*W;
        Pairs+=(Products(D)+V(0.,0.,(Second.Z-Mid.X*Mid.Y)*P.Size.Y*P.Size.Z))*W;
    };
    if(Piece.HasWindows()) for(const auto& P:Piece.WindowSolids()) Prism(P);
    if(Volume<=0.) Prism(Piece);
    check(Volume>0.);
    const V Mid=Sum/Volume;
    Pivot=Piece.Center+Piece.Angle.RotateVector(Mid);
    Kg=Piece.Kilograms();
    const V Cov=(Diags/Volume-Mid*Mid)*Kg;
    const V Off=(Products(Mid)-Pairs/Volume)*Kg;
    X=V(Cov.Y+Cov.Z,Off.X,Off.Y);
    Y=V(Off.X,Cov.X+Cov.Z,Off.Z);
    Z=V(Off.Y,Off.Z,Cov.X+Cov.Y);
}

void FFragmentMass::Join(const FFragmentMass& Other,const Rot& Angle)
{
    // Parallel-axis theorem for two groups in a common frame.
    const V Gap=Angle.UnrotateVector(Other.Pivot-Pivot);
    const double Share=Other.Kg/(Kg+Other.Kg);
    const double Reduced=Kg*Share;
    X+=Other.X+Reduced*(V::ForwardVector*Gap.SizeSquared()-Gap*Gap.X);
    Y+=Other.Y+Reduced*(V::RightVector*Gap.SizeSquared()-Gap*Gap.Y);
    Z+=Other.Z+Reduced*(Up*Gap.SizeSquared()-Gap*Gap.Z);
    Pivot+=(Other.Pivot-Pivot)*Share;
    Kg+=Other.Kg;
}

V FFragmentMass::Solve(V First,V Second,V Third,V Torque)
{
    const V Row=Second^Third;
    const double Det=First|Row;
    check(Det>0.);
    return (Row*Torque.X+(Third^First)*Torque.Y+(First^Second)*Torque.Z)/Det;
}

V FFragmentMass::Transform(const Rot& Angle,V World,bool Inverse) const
{
    const V A=Angle.UnrotateVector(World);
    return Angle.RotateVector(Inverse?Solve(X,Y,Z,A):X*A.X+Y*A.Y+Z*A.Z);
}

V FPart::Moment(V Omega,bool Inverse) const
{
    return FFragmentMass(*this).Transform(Angle,Omega,Inverse);
}

V FPart::MassCenter() const
{
    return FFragmentMass(*this).Pivot;
}

// A brick can only push on backing under its footprint. Return the
// reduced mass carried by the shared mortar patch and its area centroid.
// Both leaves come from a single cut and have the same local axes.
double FPart::MortarContact(const FPart& Outer,const FPart& Inner,V& Contact)
{
    const V Gap=Outer.Angle.UnrotateVector(Inner.Center-Outer.Center);
    if(FMath::Abs(Gap.Y)*2.>=Outer.Size.Y+Inner.Size.Y||
       FMath::Abs(Gap.Z)*2.>=Outer.Size.Z+Inner.Size.Z) return 0.;
    const Point Offset(Gap.Y,Gap.Z),Half(.5,.5);
    const Point Front(Outer.Size.Y,Outer.Size.Z),Back(Inner.Size.Y,Inner.Size.Z);
    TArray<Point> Patch;
    if(Outer.Outline.IsEmpty()) Patch={Point(0.,0.),Point(1.,0.),Point(1.,1.),Point(0.,1.)};
    else Patch=Outer.Outline;
    for(Point& P:Patch) P=(P-Half)*Front;
    if(Inner.Outline.IsEmpty()) {
        for(Point D:{Point(0.,1.),Point(1.,0.),Point(-1.,0.),Point(0.,-1.)})
            Patch=Clip(MoveTemp(Patch),Offset+D*Back*.5,D);
    } else {
        const auto& Rim=Inner.Outline;
        double Winding=0.;
        for(int i=0;i<Rim.Num();i++) Winding+=Rim[i]^Rim[(i+1)%Rim.Num()];
        for(int i=0;i<Rim.Num();i++) {
            const Point Line=(Rim[(i+1)%Rim.Num()]-Rim[i])*Back;
            const Point Normal=Point(Line.Y,-Line.X)*FMath::Sign(Winding);
            Patch=Clip(MoveTemp(Patch),Offset+(Rim[i]-Half)*Back,Normal);
            if(Patch.Num()<3) return 0.;
        }
    }
    Point Mid(0.,0.);
    const double Area=FaceCentroid(Patch,Mid);
    if(Area<.0005) return 0.;
    Contact=Outer.Center+Outer.Angle.RotateVector(V(-Outer.Size.X*.5,Mid.X,Mid.Y));
    return Area/(Outer.Area()/Outer.Kilograms()+Inner.Area()/Inner.Kilograms());
}

// Only a common cut can transmit a separating impulse between two
// cells in the same layer. Project the pressure point onto the overlap
// of their edges. Crushed joints transmit through the compressed gap.
double FPart::SharedCut(const FPart& A,const FPart& B,double Crush,V& Contact,TPair<V,V>* Edge)
{
    const V Gap=A.Angle.UnrotateVector(B.Center-A.Center);
    const double Tol=.001+Crush*(A.Brickwork()+B.Brickwork());
    if(FMath::Abs(Gap.Y)>.5*(A.Size.Y+B.Size.Y)+Tol||
       FMath::Abs(Gap.Z)>.5*(A.Size.Z+B.Size.Z)+Tol) return 0.;
    const Point Half(.5,.5),Left(A.Size.Y,A.Size.Z),Right(B.Size.Y,B.Size.Z);
    const Point Offset(Gap.Y,Gap.Z);
    const V Local=A.Angle.UnrotateVector(Contact-A.Center);
    const Point Load(Local.Y,Local.Z);
    Point EndA=(A.Outline.Last()-Half)*Left;
    for(const auto& NextA:A.Outline) {
        const Point Start=EndA;
        EndA=(NextA-Half)*Left;
        const double Length=(EndA-Start).Size();
        if(Length<.001) continue;
        const Point Along=(EndA-Start)/Length;
        Point EndB=Offset+(B.Outline.Last()-Half)*Right;
        for(const auto& NextB:B.Outline) {
            const Point P=EndB-Start;
            EndB=Offset+(NextB-Half)*Right;
            const Point Q=EndB-Start;
            const double GapP=Along^P,GapQ=Along^Q;
            if(FMath::Abs(GapP)>Tol||FMath::Abs(GapP-GapQ)>.001) continue;
            const double Lo=FMath::Max(0.,FMath::Min(P|Along,Q|Along));
            const double Hi=FMath::Min(Length,FMath::Max(P|Along,Q|Along));
            if(Hi-Lo<.001) continue;
            const Point Lift=Point(-Along.Y,Along.X)*(.5*GapP);
            auto ToWorld=[&](double Distance) {
                const Point Seat=Start+Along*Distance+Lift;
                return A.Center+A.Angle.RotateVector(V(0.,Seat.X,Seat.Y));
            };
            Contact=ToWorld(FMath::Clamp((Load-Start)|Along,Lo,Hi));
            if(Edge) *Edge=TPair<V,V>(ToWorld(Lo),ToWorld(Hi));
            return Hi-Lo;
        }
    }
    return 0.;
}

TArray<FPart::FRelease> FPart::Release(const TArray<FPart>& Pieces,V Hit,V Normal,double Lost,V Travel,V Turn,double Crush,V Drive,
    TConstArrayView<FReleaseArm> Arms,TConstArrayView<FRecoil> Recoil)
{
    // At breakup, exchange impulses at the SAME point on each side.
    // The pair is balanced in both linear and angular momentum. A local
    // normal impulse at one edge makes the near piece turn over first.
    TArray<FReleaseArm,TInlineAllocator<24>> Single;
    if(Arms.IsEmpty()) {
        for(int i=0;i<Pieces.Num();++i) Single.Add({i,1,FFragmentMass(Pieces[i])});
        Arms=Single;
    }
    TArray<FRelease> Flight;
    Flight.SetNum(Arms.Num());
    if(!Recoil.IsEmpty()) {
        // The contacted end has already received its share of the
        // rigid motion. Only the difference is available for bending.
        // Keep angular momentum until all opening impulses are in.
        check(Recoil.Num()==Arms.Num());
        for(int i=0;i<Arms.Num();++i) {
            const auto& Kick=Recoil[i];
            const auto& Body=Arms[i];
            Flight[i].Velocity=Kick.Velocity+(Kick.Spin^(Body.Mass.Pivot-Kick.Pivot));
            Flight[i].Spin=Body.Mass.Transform(Pieces[Body.Head].Angle,Kick.Spin,false);
        }
    }
    double Mass=0.;
    V Centre=V::ZeroVector;
    bool HasFacing=false;
    for(const auto& Body:Arms) {
        HasFacing|=!Pieces[Body.Head].Facing.IsEmpty();
        Centre+=Body.Mass.Pivot*Body.Mass.Kg;
        Mass+=Body.Mass.Kg;
    }
    if(Mass<=0.) return Flight;
    Centre/=Mass;
    const bool Driven=!Drive.IsZero();
    if(Driven) {
        // Travel already carries the linear impulse. Resolve its moment
        // at the actual patch against all the separated solids, including
        // each centre's orbit. A crushed joint can change these offsets.
        V Column[3]{V::ZeroVector,V::ZeroVector,V::ZeroVector};
        for(int i=0;i<Arms.Num();++i) {
            const V Arm=Arms[i].Mass.Pivot-Centre;
            for(int j=0;j<3;++j) {
                const V Axis=j==0?V::ForwardVector:j==1?V::RightVector:Up;
                Column[j]+=Arms[i].Mass.Transform(Pieces[Arms[i].Head].Angle,Axis,false)+(Arm^(Axis^Arm))*Arms[i].Mass.Kg;
            }
        }
        const V MomentAtHit=(Hit-Centre)^(Drive*Mass);
        const V Twist=FFragmentMass::Solve(Column[0],Column[1],Column[2],MomentAtHit);
        // The fracture already spent some of the impact work. If the
        // remainder cannot turn the full lever, the pressure centre
        // moves inwards. Never use braking to fund extra separation.
        const double Budget=Mass*Lost*Lost;
        const double Rotary=Twist|MomentAtHit,Prior=Turn|MomentAtHit;
        if(Rotary+2.*Prior>Budget&&Rotary>0.) {
            const double Root=FMath::Sqrt(Prior*Prior+Rotary*Budget);
            Turn+=Twist*(Prior>0.?Budget/(Root+Prior):(Root-Prior)/Rotary);
            Lost=0.;
        } else {
            Turn+=Twist;
            Lost=FMath::Sqrt(FMath::Max(0.,Budget-FMath::Max(0.,Rotary+2.*Prior))/Mass);
        }
    }
    const V LoadAxis=Driven?Drive.GetSafeNormal():Normal;
    for(int i=0;i<Arms.Num();i++) for(int j=i+1;j<Arms.Num();j++) {
        const auto& A=Pieces[Arms[i].Head];const auto& B=Pieces[Arms[j].Head];
        const V First=Arms[i].Mass.Pivot,Second=Arms[j].Mass.Pivot;
        const V Span=First-Second;
        const double Length=FMath::Max(1.,Span.Size());
        const V Mid=(First+Second)*.5;
        V Seam=Mid+(Hit-Mid).GetClampedToMaxSize(.29*Length);
        const double Nearer=(V::Dist(Second,Hit)-V::Dist(First,Hit))/Length;
        if(!A.Outline.IsEmpty()&&!B.Outline.IsEmpty()&&A.Angle.Equals(B.Angle,.0001)&&
           FMath::Abs((A.Center-B.Center)|A.Angle.Vector())<.001) {
            // Exchange one impulse per rigid pair. Subdividing a still
            // bonded end cannot make it lighter or add extra impulses.
            const V Aim=Seam;
            double Best=DBL_MAX;
            for(int a=0;a<Arms[i].Count;++a) for(int b=0;b<Arms[j].Count;++b) {
                V At=Aim;
                if(SharedCut(Pieces[Arms[i].Head+a],Pieces[Arms[j].Head+b],Crush,At)<=0.) continue;
                const double Gap=V::DistSquared(Aim,At);
                if(Gap<Best) {Best=Gap;Seam=At;}
            }
            if(Best==DBL_MAX) continue;
        }
        const V Split=Span/Length;
        // A direct strike carries the near piece into the obstruction.
        // A passive collision instead opens it along the support normal.
        const V Bend=Recoil.IsEmpty()?V::VectorPlaneProject(LoadAxis,Split)*Nearer:V::ZeroVector;
        // The punch drives the stone nearest the load into the room.
        // Its neighbours lag while they still bear on the jamb. A
        // radial burst here instead wedges the middle in the aperture.
        const bool CorePair=HasFacing&&A.Facing.IsEmpty()&&B.Facing.IsEmpty()&&
            A.Finish==TEXT("brick")&&B.Finish==A.Finish;
        V Opening=CorePair?Split*.063+Bend*(Driven?.48:-.48):Split*.315+Bend*.36;
        double CoupledMass=Arms[i].Mass.Kg*Arms[j].Mass.Kg/Mass;
        if(A.Facing.IsEmpty()!=B.Facing.IsEmpty()&&A.Finish==B.Finish&&
           FMath::Abs(FMath::Abs(Span|A.Angle.Vector())-(A.Size.X+B.Size.X)*.5)<.001) {
            // Equal and opposite impulses across the separating mortar
            // bed. Place each pair at a common point behind the facing.
            const auto& Outer=A.Facing.IsEmpty()?B:A;
            const V Out=Outer.Angle.Vector();
            const auto& Inner=A.Facing.IsEmpty()?A:B;
            CoupledMass=MortarContact(Outer,Inner,Seam);
            if(CoupledMass<=0.) continue;
            const V Radial=V::VectorPlaneProject(Seam-Hit,Out);
            const double Pressure=MortarPressure(Radial.Size());
            Opening=(Out*(.79*Pressure)+Radial.GetSafeNormal()*.22)*(A.Facing.IsEmpty()?-1.:1.);
        }
        const V Impulse=Opening*(Lost*CoupledMass);
        Flight[i].Velocity+=Impulse/Arms[i].Mass.Kg;
        Flight[j].Velocity-=Impulse/Arms[j].Mass.Kg;
        Flight[i].Spin+=(Seam-First)^Impulse;
        Flight[j].Spin-=(Seam-Second)^Impulse;
    }
    // Long moment arms can otherwise create more kinetic energy than
    // was available in the contact. Leave most of the loss in fracture.
    double Work=0.;
    for(int i=0;i<Arms.Num();i++) {
        auto& F=Flight[i];
        const V AngularMomentum=F.Spin;
        F.Spin=Arms[i].Mass.Transform(Pieces[Arms[i].Head].Angle,AngularMomentum,true);
        Work+=F.Velocity.SizeSquared()*Arms[i].Mass.Kg+(F.Spin|AngularMomentum);
    }
    const double Share=FMath::Min(1.,FMath::Sqrt(OpeningKineticFraction*Mass*Lost*Lost/FMath::Max(.001,Work)));
    for(int i=0;i<Arms.Num();i++) {
        auto& F=Flight[i];
        F.Velocity=Travel+(Turn^(Arms[i].Mass.Pivot-Centre))+F.Velocity*Share;
        F.Spin=Turn+F.Spin*Share;
    }
    return Flight;
}

static int MortarRow(double Source)
{
    int Index=0;
    const double First=LoftMortar::Courses[0].Top+.5;
    const double LocalY=Source-LoftMortar::Height*
        FMath::FloorToDouble((Source-First)/LoftMortar::Height);
    while(Index+2<int(UE_ARRAY_COUNT(LoftMortar::Courses))&&
          LoftMortar::Courses[Index+1].Top+.5<=LocalY) ++Index;
    return Index;
}

// Local punching shear in a horizontal slab. The first Voronoi cell
// directly under the impact releases. Its neighbours retain their own
// clipped boundaries so that subsequent strikes widen the actual hole.
TArray<FPart> FPart::PunchPlate(V Hit,double Radius,FRandomStream& Noise) const
{
    FPart Layer=*this;
    // The released plug consumed this work. Carrying it into every
    // adjacent lip spent a single impact again on each later contact.
    Layer.Wear=0;
    if(Layer.Outline.IsEmpty()) {
        Layer.Angle=(Layer.Angle.Quaternion()*Rot(90,0,0).Quaternion()).Rotator();
        Layer.Size=V(Size.Z,Size.Y,Size.X);
        Layer.Outline={{0,0},{1,0},{1,1},{0,1}};
    }
    const V Local=Layer.Angle.UnrotateVector(Hit-Center);
    const Point Bounds(Layer.Size.Y,Layer.Size.Z);
    const Point At=Bounds*.5+Point(Local.Y,Local.Z);
    Point Mid(0,0);
    for(const auto& Corner:Layer.Outline) Mid+=Corner*Bounds;
    const Point Inward=Mid/Layer.Outline.Num()-At;
    const Point PointOfLoad=At+Inward*(Kind==Road?FMath::Min(.013,.035*Radius/FMath::Max(1.,Inward.Size())):.013);
    TArray<Point> Anchors={PointOfLoad};
    const double RowsPerAtlas=Kind==Wall&&Finish==TEXT("brick")&&!Facing.IsEmpty()?
        112.*FCString::Atoi(*Facing.Right(1)):0.;
    const double Courses=RowsPerAtlas*UV.G;
    if(Courses>0.&&UV.R>0.&&Radius*Courses>1.3*Bounds.Y) {
        // Reflect the loaded point across a pair of mortar beds. The
        // cell boundaries then lie on the beds in the original atlas,
        // even on a remnant whose UVs have already been clipped.
        const double Course=Bounds.Y/Courses;
        const double Unit=Bounds.X/(70.*UV.R);
        const double Column=PointOfLoad.X/Unit+70.*UV.B;
        const double Row=(UV.A+(1.-PointOfLoad.Y/Bounds.Y)*UV.G)*RowsPerAtlas;
        // Sample the measured mortar in the same orientation as
        // StripCourses. A scan seam wraps from the final row to the
        // first one. Adjacent copies share a single boundary there.
        const bool Measured=Facing.StartsWith(TEXT("loft"));
        const double PixelsPerRow=LoftMortar::Height/112.;
        const double Pixel=Row*PixelsPerRow;
        auto Bed=[&](double TargetRow) {
            if(!Measured) return FMath::RoundToDouble(TargetRow);
            const double Y=TargetRow*PixelsPerRow;
            const int Index=MortarRow(Y);
            const double Start=LoftMortar::Courses[Index].Top+.5;
            const double EndY=LoftMortar::Courses[Index+1].Top+.5;
            const double Tile=LoftMortar::Height*FMath::FloorToDouble((Y-Start)/LoftMortar::Height);
            return (Tile+(Y-Tile<(Start+EndY)*.5?Start:EndY))/PixelsPerRow;
        };
        const double Rise=Noise.FRandRange(.82,1.36);
        const double Bias=Noise.FRandRange(-.29,.29);
        const double Shift=Noise.FRandRange(-.23,.23);
        for(double Side:{-1.,1.}) {
            const double Target=Radius*(Rise+Side*Bias);
            const double Level=Bed(Row-Side*Target/Course);
            const double Depth=FMath::Max(.39*Radius,(Row-Level)*Course*Side);
            Anchors.Add(PointOfLoad+Point(0.,2.*Depth*Side));
            // Tension splits one side through the clay. The other
            // side often follows a head joint for part of its length.
            const double Width=Radius*(.98/Rise+Side*Shift);
            const double Stagger=.5*(FMath::FloorToInt(Row)&1);
            const double Aim=Column+Side*Width/Unit;
            double End=FMath::RoundToDouble(Aim-Stagger)+Stagger;
            if(Measured) {
                const int Index=MortarRow(Pixel);
                double Best=DBL_MAX;
                for(int h=LoftMortar::Courses[Index].First;h<LoftMortar::Courses[Index+1].First;++h) {
                    const double Joint=70.*(1.-(LoftMortar::Heads[h]+.5)/LoftMortar::Width);
                    if(FMath::Abs(Joint-Aim)<Best) {Best=FMath::Abs(Joint-Aim);End=Joint;}
                }
            }
            const double Gap=FMath::Clamp((End-Column)*Unit*Side,.68*Width,1.28*Width);
            const Point Normal(Side,Noise.FRandRange(-.24,.24));
            Anchors.Add(PointOfLoad+Normal*(2.*Gap/Normal.SizeSquared()));
            // The oblique branch starts along the weaker diagonal,
            // leaving an intact corner on the compression side.
            const double Lean=Noise.FRandRange(.56,1.37);
            const Point Across(Side,Side*(Bias>0.?-Lean:Lean));
            Anchors.Add(PointOfLoad+Across*((Gap+Depth*Lean)*Noise.FRandRange(.86,1.54)/Across.SizeSquared()));
        }
    } else {
        // A punch spanning a narrow asphalt strip only has two banks.
        // Extra radial cells can run along a distant bank and split it
        // down its length, metres beyond the point of contact.
        const bool AcrossStrip=Kind==Road&&FMath::Min(Bounds.X,Bounds.Y)<=Radius&&
            FMath::Max(Bounds.X,Bounds.Y)>2.*Radius;
        const double Roll=Noise.FRandRange(-.3f,.3f);
        const int First=AcrossStrip&&Bounds.Y>Bounds.X?2:0;
        for(int k=First;k<8;k+=AcrossStrip?4:1) {
            const double A=Roll+(k+Noise.FRandRange(-.16f,.16f))*PI*.25;
            Anchors.Add(PointOfLoad+Point(FMath::Cos(A),FMath::Sin(A))*Radius*Noise.FRandRange(1.67f,2.14f));
        }
    }
    auto Pieces=Layer.Cells(Anchors);
    if(Pieces.IsEmpty()) return Pieces;
    if(Kind==Wall&&Brickwork()&&Facing.IsEmpty()&&BulkDensity==0.) {
        // Every prism might later become a free body. Its true mass must
        // meet the 2 kg minimum before it can share a compound inertia.
        const double Whole=Layer.Area(),Minimum=2.*Whole/Layer.Kilograms();
        for(;;) {
            double Covered=0.;
            int Small=INDEX_NONE;
            for(int i=0;i<Pieces.Num();++i) {
                const double Face=Pieces[i].Area();
                Covered+=Face;
                if(Small==INDEX_NONE&&Face<Minimum) Small=i;
            }
            if(Small==0||FMath::Abs(Covered-Whole)>.001) return {};
            if(Small==INDEX_NONE) break;
            // Each clipped cell contains its centroid. Its nearest site
            // owns that cell, even when some outer sites missed the wall.
            const V D=Layer.Angle.UnrotateVector(Pieces[Small].MassCenter()-Layer.Center);
            const Point Inside=Bounds*.5+Point(D.Y,D.Z);
            int Seed=0;
            for(int i=1;i<Anchors.Num();++i)
                if((Anchors[i]-Inside).SizeSquared()<(Anchors[Seed]-Inside).SizeSquared()) Seed=i;
            if(!Seed) return {};
            // Reclip from the original polygon. Only the undersized
            // region can change hands. Never enlarge an unpaid hole.
            Anchors.RemoveAt(Seed,1,EAllowShrinking::No);
            Pieces=Layer.Cells(Anchors);
            if(Pieces.IsEmpty()||Pieces[0].Area()>PI*Radius*Radius) return {};
        }
    }
    Pieces[0].Kind=Loose;
    if(Kind==Wall&&(!Facing.IsEmpty()||CastWall()||Finish==TEXT("mural"))) {
        for(int i=1;i<Pieces.Num();i++) {
            Pieces[i].ExposeCut(*this);
            Pieces[i].ExposeCut(Pieces[0]);
        }
    }
    return Pieces;
}

// Fired brick loses short runs along the edges of a hole. Keep the
// interior cut convex for Chaos. Give each missing course its own
// volume by cutting it from a surviving lip on measured mortar lines.
TArray<FPart> FPart::PunchBrick(V Hit,double Radius,FRandomStream& Noise) const
{
    const int Copies=FCString::Atoi(*Facing.Right(1));
    if(Copies<=0||Radius<3.*CourseHeight()) return PunchPlate(Hit,Radius,Noise);
    TArray<FPart> Pieces=PunchPlate(Hit,Radius*.88,Noise);
    if(Pieces.Num()<2) return Pieces;
    double Available=PI*Radius*Radius-Pieces[0].Area();
    const int Initial=Pieces.Num();
    TArray<FPart> Debris;
    for(int k=Initial-1;k>0&&Available>124.;--k) {
        const FPart& Lip=Pieces[k];
        if(Lip.UV.R<=0.||Lip.UV.G<=0.) continue;
        const Point Span(Lip.Size.Y,Lip.Size.Z);
        TArray<Point> Border;
        for(Point Pt:Lip.Outline) Border.Add(Pt*Span);
        for(int Edge:Lip.TornEdges) {
            const Point A=Border[Edge],B=Border[(Edge+1)%Border.Num()];
            if(FMath::Abs(B.Y-A.Y)<1.76*CourseHeight()) continue;
            const Point Mid=FMath::Lerp(A,B,Noise.FRandRange(.23,.77));
            const V WorldMid=Lip.Center+Angle.RotateVector(V(0.,Mid.X-.5*Span.X,Mid.Y-.5*Span.Y));
            if(V::Dist(WorldMid,Hit)>Radius*1.6) continue;
            // Keep at least one bond beyond each new notch. A narrow
            // strip can go free on a later impact without leaving a
            // floating shelf on the first one.
            const double Down=(Lip.UV.A+(1.-Mid.Y/Span.Y)*Lip.UV.G)*Copies*LoftMortar::Height;
            const int Row=MortarRow(Down);
            const int Next=FMath::Min(int(UE_ARRAY_COUNT(LoftMortar::Courses))-1,
                Row+Noise.RandRange(2,4));
            const double Start=LoftMortar::Courses[Row].Top+.5;
            const double Tile=LoftMortar::Height*FMath::FloorToDouble((Down-Start)/LoftMortar::Height);
            const double ScaleZ=Span.Y/(Lip.UV.G*Copies*LoftMortar::Height);
            const double High=Mid.Y+(Down-Start-Tile)*ScaleZ;
            const double Low=High-(LoftMortar::Courses[Next].Top-LoftMortar::Courses[Row].Top)*ScaleZ;
            const double Inward=FMath::Sign(A.Y-B.Y);
            double End=0.,Best=DBL_MAX;
            const double Want=Noise.FRandRange(14.,31.);
            for(int j=LoftMortar::Courses[Row].First;j<LoftMortar::Courses[Row+1].First;++j) {
                const double Joint=Span.X*(1.-(LoftMortar::Heads[j]+.5)/LoftMortar::Width-Lip.UV.B)/Lip.UV.R;
                const double Length=(Joint-Mid.X)*Inward;
                if(Length<9.||Length>40.) continue;
                if(FMath::Abs(Length-Want)<Best) {Best=FMath::Abs(Length-Want);End=Joint;}
            }
            if(Best==DBL_MAX) continue;
            // The mouth follows the old exposed edge. Clip three
            // complementary half spaces, carrying inherited seams
            // only where the new boundary overlaps the old one.
            auto Band=Border;
            TArray<FPart> Remainder;
            auto Cut=[&](Point Plane,Point Out) {
                KeepCell(Lip,Clip(Band,Plane,-Out),Remainder);
                Band=Clip(MoveTemp(Band),Plane,Out);
            };
            Cut(Point(0,Low),Point(0,-1));
            Cut(Point(0,High),Point(0,1));
            Cut(Point(End,0),Point(Inward,0));
            TArray<FPart> Chips;
            KeepCell(Lip,MoveTemp(Band),Chips);
            if(Chips.Num()!=1||Remainder.Num()!=3) continue;
            FPart& Broken=Chips[0];
            if(Broken.Area()<124.||Broken.Area()>Available) continue;
            Broken.Kind=Loose;
            Broken.Wear=0;
            double Mass=Broken.Kilograms();
            bool Bonded=true;
            for(auto& Piece:Remainder) {
                Piece.ExposeCut(Lip);
                Piece.ExposeCut(Broken);
                Mass+=Piece.Kilograms();
                if(Piece.Area()<80.||Piece.TornEdges.Num()>=Piece.Outline.Num()) Bonded=false;
            }
            if(!Bonded||FMath::Abs(Mass-Lip.Kilograms())>.001) continue;
            Available-=Broken.Area();
            Debris.Add(MoveTemp(Broken));
            Pieces.RemoveAt(k,1,EAllowShrinking::No);
            Pieces.Append(MoveTemp(Remainder));
            break;
        }
    }
    for(auto& Piece:Pieces) if(Piece.Kind==Wall)
        for(const auto& Chip:Debris) Piece.ExposeCut(Chip);
    Pieces.Append(MoveTemp(Debris));
    return Pieces;
}

// A cut inherits damage from the original perimeter. It also opens
// the common boundary with any departed stone, including neighbours
// of an earlier breach. A hit can remove just part of an edge. Split
// at the two ends of the overlap, leaving the contact solid unchanged.
bool FPart::ExposeCut(const FPart& Piece)
{
    // A top-storey bay still carries the original facade in Finish.
    // Only the jambs of a resolved opening put that scan in Facing.
    if(Kind!=Wall||(Facing.IsEmpty()&&((!CastWall()&&!HasWindows()&&Finish!=TEXT("mural"))||Finish!=Piece.Finish))||Facing!=Piece.Facing||Site!=Piece.Site||
       !Angle.Equals(Piece.Angle,.001)||FMath::Abs(Size.X-Piece.Size.X)>.01) return false;
    const bool Inherit=Piece.Kind==Wall;
    if(Inherit&&Piece.TornEdges.IsEmpty()) return false;
    const V Offset=Angle.UnrotateVector(Piece.Center-Center);
    if(FMath::Abs(Offset.X)>.01||FMath::Abs(Offset.Y)>.5*(Size.Y+Piece.Size.Y)+.01||
       FMath::Abs(Offset.Z)>.5*(Size.Z+Piece.Size.Z)+.01) return false;
    const Point Span(Size.Y,Size.Z),OtherSpan(Piece.Size.Y,Piece.Size.Z);
    const Point Shift=Point(Offset.Y,Offset.Z)+(Span-OtherSpan)*.5;
    bool Changed=false;
    for(int i=Outline.Num()-1;i>=0;--i) {
        if(TornEdges.Contains(i)) continue;
        const Point A=Outline[i],B=Outline[(i+1)%Outline.Num()];
        const Point Edge=(B-A)*Span;
        const double Length=Edge.Size();
        if(Length<.01) continue;
        const Point Axis=Edge/Length;
        double First=Length,Last=0.;
        for(int j=0;j<Piece.Outline.Num();j++) {
            if(Inherit&&!Piece.TornEdges.Contains(j)) continue;
            const Point From=Shift+Piece.Outline[j]*OtherSpan-A*Span;
            const Point To=Shift+Piece.Outline[(j+1)%Piece.Outline.Num()]*OtherSpan-A*Span;
            if(FMath::Abs(From^Axis)>.001||FMath::Abs(To^Axis)>.001) continue;
            const double U=From|Axis,W=To|Axis;
            if((W>U)!=Inherit) continue;
            const double L=FMath::Max(0.,FMath::Min(U,W)),H=FMath::Min(Length,FMath::Max(U,W));
            if(H-L<.01) continue;
            First=FMath::Min(First,L);
            Last=FMath::Max(Last,H);
        }
        if(Last<=First) continue;
        const bool SplitStart=First>.01;
        const bool SplitEnd=Length-Last>.01;
        if(SplitEnd) Outline.Insert(FMath::Lerp(A,B,Last/Length),i+1);
        if(SplitStart) Outline.Insert(FMath::Lerp(A,B,First/Length),i+1);
        for(int& Index:TornEdges) if(Index>i) Index+=int(SplitStart)+int(SplitEnd);
        TornEdges.Add(i+int(SplitStart));
        Changed=true;
    }
    return Changed;
}

// Keep every clipped polygon in its own local frame and remap the
// existing UVs. Repeated fracture cannot refill an earlier opening.
static void KeepCell(const FPart& Parent,TArray<Point> Cell,TArray<FPart>& Pieces)
{
    if(Cell.Num()<3) return;
    const FBox2D Bounds(Cell);
    const Point Mid=Bounds.GetCenter(),Span=Bounds.GetSize();
    if(Span.X<.01||Span.Y<.01) return;
    FPart Stone=Parent;
    Stone.TornEdges.Reset();
    if(Stone.Kind==FPart::Loose) Stone.Wear=0;
    Stone.BendLimit=DBL_MAX;
    Stone.Center+=Stone.Angle.RotateVector(V(0,Mid.X-Parent.Size.Y*.5,Mid.Y-Parent.Size.Z*.5));
    Stone.Size=V(Parent.Size.X,Span.X,Span.Y);
    const auto& UV=Parent.UV;
    Stone.UV=FLinearColor(UV.R*Span.X/Parent.Size.Y,UV.G*Span.Y/Parent.Size.Z,UV.B+Bounds.Min.X*UV.R/Parent.Size.Y,
                          UV.A+(1-Bounds.Max.Y/Parent.Size.Z)*UV.G);
    for(auto& Pt:Cell) Pt=(Pt-Bounds.Min)/Span;
    Stone.Outline=MoveTemp(Cell);
    if(Stone.Area()>.001) Pieces.Add(MoveTemp(Stone));
}

// A standing storey resolves the struck bay at mortar joints.
// When its bearings fail the crack can run through the thinner web
// above and below an opening. Both sides inherit the same cut plane.
TArray<FPart> FPart::SplitBays(const FStreetTuning& Settings,V Tip,TArray<FPart>* LostPanes,TConstArrayView<V> Bearings,TArray<V>* OpenBeds,bool SingleBay) const
{
    if((Kind!=Wall&&Kind!=Hanging)||!HasWindows()||UV.R<.999f) return {};
    const int Bays=Finish.StartsWith(TEXT("factory"))?5:6;
    FRandomStream Fault(GetTypeHash(Center));
    const int Short=Fault.RandRange(0,Bays/2);
    const double Margin=Bays==5?35.:Finish.StartsWith(TEXT("loft"))?52.:39.;
    TArray<Point> Rest;
    for(Point Q:Outline) Rest.Emplace(Q.X*Size.Y,Q.Y*Size.Z);
    TArray<FPart> Sections;
    uint8 Broken=0;
    const bool Falling=Kind==Hanging;
    const double Across=Angle.UnrotateVector(Tip).Y;
    // The compressed end of the bed is the last to rack. A crack
    // starting at the free end runs through the unreinforced masonry
    // above and below the glass, leaving isolated bonded openings
    // where arching can still transfer load into the next pier.
    int Seat=Across>.18?0:Across<-.18?Bays-1:Short;
    TArray<FPart> Panes;
    const auto Frame=Falling?WindowFrame(&Panes):TArray<FPart>{};
    int Arch=Falling?(Seat+Fault.RandRange(2,Bays-2))%Bays:-1;
    // A compressed end cannot carry a whole window surround once
    // its corner pier is gone. Check both arches against the real
    // bearings, including across the return wall at a corner.
    // Once the last seat goes the whole wall falls without racking.
    if(Falling&&!Bearings.IsEmpty()&&Settings.BearingSlip>0.) {
        const double Width=Size.Y/Bays;
        for(const auto& Pane:Panes) {
            const bool End=Seat>=0&&Pane.GlazedBays==(1<<Seat);
            if(!End&&(Arch<0||Pane.GlazedBays!=(1<<Arch))) continue;
            double Reach=DBL_MAX;
            for(V Support:Bearings) Reach=FMath::Min(Reach,V::Dist2D(Support,Pane.Center));
            const double Free=FMath::Max(0.,Reach-Width);
            const double Rotation=Settings.BearingSlip*Free/(Size.Y*Pane.Size.Z);
            // A sloping bed can take a course off the lintel or sill.
            // At either jamb, only the masonry left in the clipped
            // polygon can carry shear. The bounding rectangle includes
            // material which may already be on the ground.
            const double Mid=Angle.UnrotateVector(Pane.Center-Center).Y;
            double Web=Size.Z-Pane.Size.Z;
            for(double Side:{-.5,.5}) {
                const double U=.5+(Mid+Side*Pane.Size.Y)/Size.Y;
                double Bottom=1.,Top=0.;
                Point A=Outline.Last();
                for(Point B:Outline) {
                    if(FMath::Abs(B.X-A.X)>1.e-9&&U>=FMath::Min(A.X,B.X)&&U<=FMath::Max(A.X,B.X)) {
                        const double Z=FMath::Lerp(A.Y,B.Y,(U-A.X)/(B.X-A.X));
                        Bottom=FMath::Min(Bottom,Z);
                        Top=FMath::Max(Top,Z);
                    }
                    A=B;
                }
                Web=FMath::Min(Web,FMath::Max(.0,(Top-Bottom)*Size.Z-Pane.Size.Z));
            }
            if(Rotation*Pane.Size.Y>Web*.028*Settings.BendScale(*this)) {
                if(End) Seat=-1;
                else Arch=-1;
            }
        }
    }
    for(int First=0;First<2*Bays;) {
        // Count half bays. Odd stations intersect an opening.
        int Next=First+(SingleBay||First==4*Short?2:4);
        if(Falling) {
            Next=First?First+2:1;
            if(Next/2==Seat||Next/2==Arch) Next+=2;
        }
        if(Next>=2*Bays) break;
        const double X=Size.Y*Next/(2.*Bays);
        const double Lean=FMath::Abs(Across)>.18?FMath::Sign(Across):Fault.RandRange(0,1)*2.-1.;
        const bool Aperture=Next&1;
        const double Span=Aperture?Size.Y/Bays*(Finish.StartsWith(TEXT("loft"))?.166:.314):Margin;
        const double Slope=Lean*Span*Fault.FRandRange(.51,1.);
        const Point A(X+(Aperture?Slope:Fault.FRandRange(-Margin,Margin)),0.);
        const Point B(X+(Aperture?-Slope:Fault.FRandRange(-Margin,Margin)),Size.Z);
        if(Aperture) {
            const uint8 Bay=1<<(Next/2);
            Broken|=Bay;
            // Where this shear plane runs out into the opening, the
            // lintel and sill each lose their first piece of mortar.
            if(OpenBeds) for(const auto& Pane:Panes) if(Pane.GlazedBays==Bay) {
                const double Mid=Angle.UnrotateVector(Pane.Center-Center).Z;
                for(double End:{-.5,.5}) {
                    const double Z=Mid+End*Pane.Size.Z;
                    const double Y=FMath::Lerp(A.X,B.X,.5+Z/Size.Z)-.5*Size.Y;
                    OpenBeds->Add(SpallSite(Center+Angle.RotateVector(V(0,Y,Z)),Frame));
                }
            }
        }
        const Point Normal(Size.Z,A.X-B.X);
        KeepCell(*this,Clip(Rest,A,Normal),Sections);
        Rest=Clip(MoveTemp(Rest),A,-Normal);
        First=Next;
    }
    KeepCell(*this,MoveTemp(Rest),Sections);
    if(Falling) {
        for(const auto& Pane:Panes) {
            if(Pane.GlazedBays&Broken) {
                if(LostPanes) LostPanes->Add(Pane);
                continue;
            }
            const double U=Pane.UV.B+.5*Pane.UV.R;
            for(auto& Section:Sections)
                if(U>=Section.UV.B&&U<Section.UV.B+Section.UV.R) Section.GlazedBays|=Pane.GlazedBays;
        }
        // Racking concentrates in the narrow masonry between two
        // broken sashes. Start one shear fracture where the slip
        // relative to the remaining web width is largest. The steeper
        // diagonal is limited by the actual head and sill, so both new
        // pieces stay joined to their own side of the window opening.
        const double Slip=Settings.BearingSlip*FMath::Abs(Across);
        double Worst=.028*Settings.BendScale(*this);
        int Weak=INDEX_NONE;
        double Rise=0.;
        for(int i=0;i<Sections.Num();++i) {
            const auto& Pier=Sections[i];
            if(Pier.GlazedBays) continue;
            TArray<FPart> Sashes;
            Pier.WindowFrame(&Sashes);
            if(Sashes.Num()!=2) continue;
            const double Width=Pier.Size.Y-Sashes[0].Size.Y-Sashes[1].Size.Y;
            if(Width<48.) continue;
            const double Rack=Slip/Width;
            if(Rack>Worst) {
                Weak=i; Worst=Rack;
                Rise=FMath::Min(Sashes[0].Size.Z,Sashes[1].Size.Z);
            }
        }
        if(Weak>=0) {
            const FPart Pier=Sections[Weak];
            TArray<Point> Hull;
            for(Point Q:Pier.Outline) Hull.Emplace(Q.X*Pier.Size.Y,Q.Y*Pier.Size.Z);
            const double Run=Pier.Size.Y;
            const double Drop=Rise*Fault.FRandRange(.48,.79)*FMath::Sign(Across);
            const double Mid=Pier.Size.Z*.5+Rise*Fault.FRandRange(-.041,.041);
            const Point From(0.,Mid-.5*Drop),Normal(-Drop,Run);
            TArray<FPart> Wedges;
            KeepCell(Pier,Clip(Hull,From,Normal),Wedges);
            KeepCell(Pier,Clip(MoveTemp(Hull),From,-Normal),Wedges);
            if(Wedges.Num()==2) {
                Sections[Weak]=MoveTemp(Wedges[0]);
                Sections.Add(MoveTemp(Wedges[1]));
            }
        }
    }
    return Sections;
}

// Bending opens the mortar from one edge first. A shear crack crosses
// the course at an angle instead of leaving equal lengths of brickwork.
TArray<FPart> FPart::Shear(int Sections,FRandomStream& Noise) const
{
    TArray<Point> Rest;
    for(Point Q:Outline) Rest.Emplace(Q.X*Size.Y,Q.Y*Size.Z);
    TArray<FPart> Pieces;
    const bool Tall=Size.Z>Size.Y;
    for(int k=1;k<Sections;k++) {
        const double Start=(k+Noise.FRandRange(-.425,.425))/Sections;
        const double FinishAt=(k+Noise.FRandRange(-.425,.425))/Sections;
        const Point A=Tall?Point(0,Start*Size.Z):Point(Start*Size.Y,0);
        const Point B=Tall?Point(Size.Y,FinishAt*Size.Z):Point(FinishAt*Size.Y,Size.Z);
        const Point Normal=Tall?Point(A.Y-B.Y,B.X):Point(B.Y,A.X-B.X);
        KeepCell(*this,Clip(Rest,A,Normal),Pieces);
        Rest=Clip(MoveTemp(Rest),A,-Normal);
    }
    KeepCell(*this,MoveTemp(Rest),Pieces);
    return Pieces;
}

TArray<FPart> FPart::Cells(const TArray<Point>& Sites) const
{
    TArray<Point> Border;
    for(auto Pt:Outline) Border.Emplace(Pt.X*Size.Y,Pt.Y*Size.Z);
    TArray<FPart> Result;
    for(auto A:Sites) {
        auto Cell=Border;
        for(auto B:Sites) if(A!=B) {
            Cell=Clip(MoveTemp(Cell),(A+B)*.5,B-A);
            if(Cell.Num()<3) break;
        }
        if(Cell.Num()<3) continue;
        KeepCell(*this,MoveTemp(Cell),Result);
    }
    return Result;
}

// Subtract the glass apertures in the same facade coordinates that drive
// recess shading. Clip the stored border too, so another cut cannot put
// material back in a previously damaged wall.
TArray<FPart> FPart::WindowFrame(TArray<FPart>* Panes) const
{
    const bool Foundry=Finish.StartsWith(TEXT("factory"));
    const bool Limestone=Finish.StartsWith(TEXT("limestone"));
    if(!HasWindows()||UV.R<=0||UV.G<=0) return {};
    const int Floors=3*FCString::Atoi(*Finish.Right(1));
    if(Floors<1) return {};
    const int Bays=Foundry?5:6;
    const double Half=Foundry?.335:Limestone?.314:.166;
    const double Row=FMath::FloorToDouble((UV.A+.5*UV.G)*Floors);
    const double Lower=FMath::Clamp(1.-((Row+.807)/Floors-UV.A)/UV.G,0.,1.);
    const double Upper=FMath::Clamp(1.-((Row+.193)/Floors-UV.A)/UV.G,0.,1.);
    TArray<FPart> Pieces;
    auto Rectangle=[&](double X0,double Z0,double X1,double Z1,uint8 Bay=0) {
        if(X1-X0<1.e-5||Z1-Z0<1.e-5) return;
        auto Border=Clip(Outline,Point(X0,Z0),Point(-1,0));
        Border=Clip(MoveTemp(Border),Point(X1,Z1),Point(1,0));
        Border=Clip(MoveTemp(Border),Point(X0,Z0),Point(0,-1));
        Border=Clip(MoveTemp(Border),Point(X1,Z1),Point(0,1));
        if(Border.Num()<3) return;
        FPart Piece=*this;
        Piece.Kind=Loose;
        Piece.Wear=0;
        Piece.ContactMass=0;
        Piece.Facing=Finish;
        Piece.GlazedBays=Bay;
        Piece.Finish=Limestone?TEXT("ph_edge"):TEXT("brick");
        if(Bay) {
            Piece.Finish=TEXT("sash");
            Piece.Size.X=2.4;
            Piece.Center+=Angle.Vector()*((Size.X-Piece.Size.X)*.5-2.);
        }
        for(auto& Corner:Border) Corner*=Point(Size.Y,Size.Z);
        KeepCell(Piece,MoveTemp(Border),Bay?*Panes:Pieces);
    };
    Rectangle(0,0,1,Lower);
    Rectangle(0,Upper,1,1);
    double Start=0;
    for(int k=0;k<Bays;k++) {
        const double A=((k+.5-Half)/Bays-UV.B)/UV.R;
        const double B=((k+.5+Half)/Bays-UV.B)/UV.R;
        if(B<=0||A>=1) continue;
        Rectangle(Start,Lower,FMath::Max(0.,A),Upper);
        if(Panes) Rectangle(FMath::Max(0.,A),Lower,FMath::Min(1.,B),Upper,1<<k);
        Start=FMath::Min(1.,B);
    }
    Rectangle(Start,Lower,1.,Upper);
    return Pieces;
}

// Centres of the three steel rails from the top of each 256 px
// storey, then the half width. The glass and the cut share this scan.
FLinearColor FPart::RailPixels(const FString& Elevation)
{
    if(Elevation.StartsWith(TEXT("loft"))) return FLinearColor(123.5f,135.5f,149.5f,4.f);
    if(Elevation.StartsWith(TEXT("limestone"))) return FLinearColor(139.5f,149.5f,167.5f,4.f);
    if(Elevation.StartsWith(TEXT("factory"))) return FLinearColor(134.5f,144.5f,154.5f,4.f);
    return FLinearColor::Transparent;
}

void FPart::OpenSash(V At,double Reach,TArray<FPart>& InFrame)
{
    if(Kind!=Wall||Finish!=TEXT("sash")||UV.G<=0.||Facing.IsEmpty()) return;
    const auto Rails=RailPixels(Facing);
    const int Floors=3*FCString::Atoi(*Facing.Right(1));
    if(Rails.A<=0.f||Floors<=0) return;
    const int Row=FMath::FloorToInt((UV.A+.5*UV.G)*Floors);
    if(Row<0||Row>=Floors) return;
    const double PerPixel=Size.Z/(256.*Floors*UV.G);
    const double Height=Size.Z-((Row-Floors*double(UV.A))*256.+Rails.Component(Row%3))*PerPixel;
    const double Half=Rails.A*PerPixel;
    // A surviving upper or lower pane already has a rail at its edge.
    if(Height<=Half||Height>=Size.Z-Half) return;
    TArray<Point> Sheet;
    for(Point Q:Outline) Sheet.Emplace(Q.X*Size.Y,Q.Y*Size.Z);
    const Point Along(0.,1.),Seat(0.,Height);
    FPart Fixed=*this;
    Fixed.Wear=0.;
    Fixed.Scars.Reset();
    FPart Rail=Fixed;
    Rail.Finish=TEXT("wroughtIron");
    Rail.Size.X=5.4;
    Rail.Center-=Angle.Vector()*(.5*(Size.X+Rail.Size.X)+.6);
    Rail.BulkDensity=FPart::HollowSteel;
    auto Strip=Clip(Sheet,Seat-Along*Half,-Along);
    KeepCell(Rail,Clip(MoveTemp(Strip),Seat+Along*Half,Along),InFrame);
    // A scored star already spans the sheet. A wide impact can also
    // load both lights. Otherwise the remote pane stays in its rebate.
    const double Offset=Angle.UnrotateVector(At-Center).Z+.5*Size.Z-Height;
    if(!Scars.IsEmpty()||FMath::Abs(Offset)<=Reach+Half) return;
    const Point Divide=Offset<0.?Along:-Along;
    TArray<FPart> Panes;
    KeepCell(*this,Clip(Sheet,Seat,Divide),Panes);
    KeepCell(Fixed,Clip(MoveTemp(Sheet),Seat,-Divide),Panes);
    if(Panes.Num()!=2||Panes[0].Area()<50.||Panes[1].Area()<50.) return;
    InFrame.Add(MoveTemp(Panes[1]));
    *this=MoveTemp(Panes[0]);
}

// The renderer, Chaos and soft contacts must leave the same holes.
TArray<FPart> FPart::WindowSolids() const
{
    if(!HasWindows()) return {};
    const bool Partial=(Kind==Hanging||Kind==Retained||Kind==FallingSpan)&&UV.R<.999f;
    if(Kind!=Loose&&!Partial) return {};
    TArray<FPart> Panes;
    auto Border=WindowFrame(GlazedBays?&Panes:nullptr);
    if(!Border.IsEmpty()) for(auto& Pane:Panes)
        if(Pane.GlazedBays&GlazedBays) Border.Add(MoveTemp(Pane));
    return Border;
}

// Exact nearest point on a convex extrusion in the displaced wall frame.
// Distances in normalized UV coordinates would favour the longer axis.
V FPart::ClosestOnPrism(V Observer) const
{
    check(Outline.Num()>=3);
    const V At=Angle.UnrotateVector(Observer-Center);
    const Point Span(Size.Y,Size.Z);
    const Point Query(At.Y,At.Z);
    Point Previous=(Outline.Last()-Point(.5,.5))*Span;
    Point Closest=Previous;
    double Best=DBL_MAX;
    bool Positive=false,Negative=false;
    for(const auto& UVPoint:Outline) {
        const Point End=(UVPoint-Point(.5,.5))*Span;
        const Point Edge=End-Previous;
        const double Side=Edge^(Query-Previous);
        Positive|=Side>.00001;
        Negative|=Side<-.00001;
        if(Edge.SizeSquared()>.000001) {
            const Point Near=Previous+Edge*FMath::Clamp(((Query-Previous)|Edge)/Edge.SizeSquared(),0.,1.);
            const double Gap=(Query-Near).SizeSquared();
            if(Gap<Best) {Closest=Near;Best=Gap;}
        }
        Previous=End;
    }
    if(!Positive||!Negative) Closest=Query;
    return Center+Angle.RotateVector(V(FMath::Clamp(At.X,-Size.X*.5,Size.X*.5),Closest.X,Closest.Y));
}

// Sample the outer skin of the actual displaced span. A wall may
// already be missing a corner, or the sample may cross a broken sash.
// Floors use the large face of the slab in its current orientation.
V FPart::SpallSite(V At,TConstArrayView<FPart> Frame) const
{
    V Local=Angle.UnrotateVector(At-Center);
    if(Outline.IsEmpty()) {
        const V Extent=.5*Size;
        Local.Z=Local.Z<0.?-Extent.Z:Extent.Z;
        return Center+Angle.RotateVector(Local.BoundToBox(-Extent,Extent));
    }
    Local.X=.5*Size.X;
    const V Face=Center+Angle.RotateVector(Local);
    if(Frame.IsEmpty()) return ClosestOnPrism(Face);
    double Best=DBL_MAX;
    V SitePoint=Face;
    for(const FPart& Piece:Frame) {
        const V Spot=Piece.ClosestOnPrism(Face);
        const double Gap=V::DistSquared(Spot,Face);
        if(Gap<Best) {Best=Gap;SitePoint=Spot;}
    }
    return SitePoint;
}

// Differential motion of the jambs racks the sash. Transmitted
// shock decays with distance from the actual point of impact.
uint8 FPart::IntactGlass(const TArray<FPart>& Panes,V At,V Spin,double Stop,double Limit) const
{
    uint8 Remaining=0;
    for(const auto& Pane:Panes) {
        const double Reach=V::Distance(At,Pane.Center);
        const V Across=Angle.RotateVector(V(0,Pane.Size.Y,0));
        const double Rack=(Spin^Across).Size();
        const double Shock=(Stop+.58*Rack)/(1.+FMath::Square(Reach/255.));
        if(Shock<Limit) Remaining|=Pane.GlazedBays;
    }
    return Remaining;
}

// The cloth tears along the load line, leaving the two metal tubes.
// Preserve the warp coordinate so the original stripe pattern survives.
TArray<FPart> FPart::TearCanopy(V At) const
{
    TArray<FPart> Debris;
    if(!FabricCanopy()) return Debris;
    const V Strike=Angle.UnrotateVector(At-Center);
    const double Seam=FMath::Clamp(.5+Strike.Y/Size.Y,.22,.78);
    for(int Side:{-1,1}) {
        FPart Tube=*this;
        Tube.Kind=Loose;
        Tube.Wear=0;
        Tube.Finish=TEXT("canopyRail");
        Tube.Size=V(3.8,3.8,Size.Y);
        Tube.Center=Center+Angle.RotateVector(V(Side*(Size.X*.5-2.),0.,0.));
        Tube.Angle=(Angle.Quaternion()*FQuat(V::ForwardVector,PI*.5)).Rotator();
        Debris.Add(Tube);
        const double Start=Side<0?0.:Seam,End=Side<0?Seam:1.;
        FPart Strip=*this;
        Strip.Kind=Loose;
        Strip.Wear=0;
        Strip.Finish=TEXT("folded_")+Finish.RightChop(7);
        Strip.Size=V(Size.X*.32,Size.Y*(End-Start),16.);
        Strip.Center=Center+Angle.RotateVector(V(0.,Size.Y*((Start+End)*.5-.5),0.));
        Strip.UV.R=End-Start;
        Strip.UV.A=Start;
        Debris.Add(Strip);
    }
    return Debris;
}

float FPart::SpecificGravity() const
{
    if(Kind==Meat) return .84f;
    // The open crown carries air between branches. Its bounding box
    // is not solid timber. DropFork uses the wood volume of each stem.
    if(Finish==TEXT("bough")||Finish==TEXT("bark")) return float(GreenWoodDensity/.001);
    if(Finish==TEXT("log")||Finish==TEXT("barkPlank")) {
        const double Volume=Size.X*Area()*(Finish==TEXT("log")?UE_DOUBLE_PI*.25:1.);
        const double Kg=ContactMass>0.f?ContactMass:Kilograms();
        if(Volume>0.&&Kg>0.) return float(Kg/(.001*Volume));
    }
    return 2.1f;
}

void FPart::ReleasePanel()
{
    Kind=Loose;
    // The fitted shop door includes its channel. Only the laminate
    // leaves that channel, centred on the original glass plane. Set
    // this before subdivision, inertia, drawing and collision cooking.
    if(Glazing()&&Finish.EndsWith(TEXT("_pane"))&&Facing.IsEmpty())
        Size.X=FMath::Min(Size.X,LaminateCm);
}

double FPart::Kilograms() const
{
    if(BulkDensity>0.) return Size.X*Area()*BulkDensity;
    // One bay carries 10.5 kg of rail and 4.9 kg of treated cloth.
    if(Soffit()) return SoffitStock*Size.X*Size.Y;
    if(CanopyRail()) return Size.Z*(5.25/248.5);
    if(FabricCanopy()||FoldedCanvas())
        return Size.Y*((FoldedCanvas()?4.9:15.4)/248.5);
    // Floor plates retain the same mass on both sides of a fracture.
    // Capping only the intact plate creates mass at its first contact.
    if((Kind==FallingSpan||Kind==Loose)&&HasWindows()) {
        auto Border=WindowFrame();
        if(!Border.IsEmpty()) {
            double Total=0;
            // Small slivers belong to the same body. Apply the minimum
            // rigid-body mass once, not once per hull around the opening.
            for(const auto& Piece:Border) Total+=Piece.Area();
            return FMath::Max(2.,Size.X*Total*.0016);
        }
    }
    // The curved plate's query hull spans its bend. Only the steel
    // sheet and ribs contribute weight, including when cut in two.
    if(Finish==TEXT("cisternPlate")) return Area()*.00356;
    // 0.9 mm steel with folded returns. Collision encloses the section.
    if(RollingDoor()) return Area()*.00087;
    // The thin galvanized casing, motor and grille occupy a small
    // fraction of the contact box. A detached half retains half the mass.
    if(Finish==TEXT("roofVent")) return 47.*Size.X*Area()/(124.*114.*78.);
    if(Finish==TEXT("ventCap")) return 14.*Size.X*Area()/(134.*126.*8.);
    const double Density=TimberStock()?.00039:.0016;
    // The fitted channel contributes no mass to a free shard.
    if(Glazing()) return FMath::Max(.08,LaminateCm*Area()*.00245);
    return FMath::Max(2.,Size.X*Area()*Density);
}

