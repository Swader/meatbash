#include "Simulation.h"
#include "Async/ParallelFor.h"

float FFlood::RunoutFraction(int Cell) const
{
    if(Cell<0||Cell>=Cells||H[Cell]<=1.f||Bed[Cell]>=450.f) return 0.f;
    if(Aperture.IsEmpty()||Aperture[Cell]>=1.f) return 1.f;
    // At the rim a partial aperture can be a raised steel course.
    // Farther out it measures loss of submerged flow area alone.
    return Aperture[Cell]>0.f&&V::DistSquared2D(AtCell(Cell),Origin)>=FMath::Square(CourseLimit)?
        Aperture[Cell]:0.f;
}

namespace {
constexpr int FilmRows=FFlood::FBreaker::Rows;
constexpr double FilmFree=.61;
constexpr double FilmSpan=1.72;
constexpr double FilmEnd=.89;
constexpr double SlitShear=.32;

// Fraction of a pressure ray's ballistic descent to a lower pool.
double SlitAge(double Time,double Lift,double Fall,double Gravity)
{
    return Time*Gravity/(Lift+FMath::Sqrt(Lift*Lift+2.*Gravity*Fall));
}

// Include the free edges of the expanding strip. Leave partly
// submerged plates to the height-resolved slit solver.
bool ClearCrestRun(const FFlood& Pool,V From,V Run,double Duration,V Edge)
{
    const int Steps=FMath::Max(1,FMath::CeilToInt(Duration*Run.Size()/(.65*FFlood::Width)));
    const int Lanes=FMath::Max(1,FMath::CeilToInt(Edge.Size()/(.65*FFlood::Width)));
    for(int j=0;j<=Steps;++j) {
        const V At=From+Run*(Duration*j/Steps);
        for(int k=-Lanes;k<=Lanes;++k) {
            const int Cell=Pool.CellAt(At+Edge*(double(k)/Lanes));
            if(Cell<0||Pool.Bed[Cell]>=450.f||(!Pool.Aperture.IsEmpty()&&Pool.Aperture[Cell]<1.f)) return false;
        }
    }
    return true;
}

// The centre pays the impact. Neighbouring lanes of the same age
// can still be aloft after different impulses across the front.
bool ParcelReturned(const FFlood::FBreaker& A,double G,double Time,double Rise,int Lane)
{
    if(A.ReturnedAt<=0.f||Time<A.ReturnedAt) return false;
    if(A.KickZ>=0.||A.FirstWet<=0.f||Time>=A.Life) return true;
    if(Time>=A.Age&&(Lane==FFlood::FBreaker::Bands/2||!A.SupplyLine)) return true;
    const double Hit=double(A.ReturnedAt)-A.FirstWet;
    if(A.Age-Time>=Hit) return true;
    if(Rise>Hit*(A.Throw.Z-.5*G*Hit)+A.MeetRise(Hit)) return false;
    // A lower reach can still be clear below the tip's entry height.
    // Follow the local surface and the strand's entry history only
    // within the surveyed run. Drift continues during the release delay.
    if(!A.SupplyLine) return true;
    const V Run=Flat(A.Flow+A.Throw);
    return ((A.Flow*A.Age+A.Throw*Time)|Run)>Run.SizeSquared()*A.Life;
}

bool AirborneFlank(const FFlood& Pool,const FFlood::FBreaker& A,const V& Base,double Speed,double Feed);

// Follow the centre knots used by DrawBreakers. The first two rows
// trail the free film (progress <= .14). The centre tip has landed.
bool AirborneTail(const FFlood& Pool,const FFlood::FBreaker& A)
{
    const V Base=A.Foot+A.Flow*A.Age;
    const double Speed=A.Throw.Size(),Feed=A.Pulse(Speed);
    for(int y=2;y<FilmRows-1;++y) {
        const double Shed=Feed*(1.-double(y)/(FilmRows-1));
        const double Time=A.Age-Shed;
        const V Parcel=Base+(A.Throw-Up*(.5*Pool.Gravity*Time))*Time+Up*(A.SourceLift(Shed,Speed)+A.MeetRise(A.Age,Shed));
        if(ParcelReturned(A,Pool.Gravity,Time,Parcel.Z-Base.Z,FFlood::FBreaker::Bands/2)) continue;
        const int Cell=Pool.CellAt(Parcel);
        if(Pool.RunoutFraction(Cell)>0.f&&Parcel.Z>Pool.SurfaceZ(Parcel-Pool.Origin,Cell)) return true;
    }
    // A hit can brake the centre without stopping the shoulders.
    return A.KickZ<0.&&A.FirstWet>0.f&&A.SupplyLine&&AirborneFlank(Pool,A,Base,Speed,Feed);
}

V SlitTravel(const FFlood::FBreaker& A,double G,double Time,double Rise,double VelocityScale,
             const V& Side,double Wing,double Ridge)
{
    // All heights follow the measured pressure ray until
    // they are outside the last half-cell checked for steel.
    V D=A.Throw*(Time*VelocityScale)+Up*(Rise-.5*G*Time*Time);
    const double FreeRun=D.Size2D()-.5*FFlood::Width;
    if(FreeRun>0.) {
        const V Out=Dir(A.Throw);
        const double Turn=(2.*Wing+SlitShear*Ridge)*A.HalfWidth/FFlood::Width;
        D+=(Dir(Out+Side*Turn)-Out)*FreeRun;
    }
    return D;
}
}

// The sheet conserves volume and momentum. These short-lived overturned
// surfaces trace the sub-cell motion that a single height field cannot show.
void FFlood::BreakSurface(V Foot,V Flow,V Launch,float Radius,float HalfHeight)
{
    if(Breakers.Num()>=BreakerLimit||Launch.Z<=0.) return;
    if(Breakers.Num()>0) {
        for(int k=Breakers.Num()-1;k>=0;k--) {
            const auto& A=Breakers[k];
            if(A.Age>.072f||A.HalfWidth>Radius*1.6f) continue;
            if(V::DistSquared(A.Foot+A.Flow*A.Age,Foot)<Radius*Radius*.59f) return;
        }
    }
    const float Phase=FMath::Fmod(Foot.X*.149+Foot.Y*.117+Seconds*11.83,6.283185);
    // A tall vertical slit can keep feeding while the head changes.
    // Re-sample it after the first cell of water has crossed the rim.
    const float FeedTime=HalfHeight>0.f?float(FMath::Min(Width,2.f*HalfHeight)/Launch.Size()):0.f;
    Breakers.Add({Foot,Flow,Launch,Radius,0.f,float(2.*Launch.Z/double(Gravity)),Phase,HalfHeight,FeedTime});
    if(!ReserveImpact(8)) return;
    const V Tangent=Up^Dir(Launch);
    for(int k=0;k<8;k++) {
        const double A=Phase+k*2.399963;
        const double Cross=FMath::Sin(A);
        if(HalfHeight>0.f) {
            const double Rise=HalfHeight*Cross*.83;
            const V Exit=Launch*FMath::Sqrt(1.-2.*Gravity*Rise/Launch.SizeSquared());
            Sprays.Add({Foot+Up*Rise,Exit,.89f,float(1.9+1.4*FMath::Cos(3.*A))});
            continue;
        }
        const V Offset=Tangent*Cross*Radius*.83;
        const V Velocity=Flow+Launch*(1.09+.35*FMath::Cos(1.7*A))+Tangent*Cross*93;
        Sprays.Add({Foot+Offset+Up*7,Velocity,.89f,float(1.9+1.4*FMath::Cos(3.*A))});
    }
}

// A deep moving shoulder can break well behind the shallow toe.
// Follow the resolved film along the current. A convex arc sheds its
// upper parcel when gravity alone cannot turn it through that curvature.
void FFlood::PeelCrests()
{
    if(Gravity<=0.f||Breakers.Num()>=BreakerLimit) return;
    struct FRelease {V Root,Axis;double Speed,Lift,Radius,Depth;};
    TArray<FRelease,TInlineAllocator<24>> Peaks;
    auto OpenWater=[&](int i) {
        return i>=0&&H[i]>.5f*Width&&Bed[i]<450.f;
    };
    for(int i=0;i<Cells;++i) {
        if(H[i]<Width||!OpenWater(i)) continue;
        const double Speed2=(FMath::Square(double(Qx[i]))+FMath::Square(double(Qy[i])))/FMath::Square(double(H[i]));
        if(Speed2<=Gravity*Width) continue;
        const double Speed=FMath::Sqrt(Speed2);
        const V Axis=V(Qx[i],Qy[i],0.)/(H[i]*Speed);
        V Root=AtCell(i);
        const V Front=Root+Axis*Width,Rear=Root-Axis*Width;
        const int Ahead=CellAt(Front),Behind=CellAt(Rear);
        // The shoulder and its supply need depth. The falling side
        // needs open water to land in, even over a shallow shelf.
        // The full trajectory and its wings still check every plate.
        if(Ahead==i||Behind==i||!OpenWater(Behind)||RunoutFraction(Ahead)<=0.f) continue;
        Root.Z=SurfaceZ(Root-Origin,i);
        const double Down=Root.Z-SurfaceZ(Front-Origin,Ahead);
        if(Down<=0.) continue;
        const double Upstream=Root.Z-SurfaceZ(Rear-Origin,Behind);
        const double Bend=Down+Upstream;
        if(Bend<=0.) continue;
        // Q/H is horizontal speed. For slope angle a, the parcel
        // travels at Speed/cos(a), the normal load is g*cos(a) and
        // curvature is Bend*cos(a)^3 / Width^2. The slope factors
        // cancel at separation. A straight incline still pays no lift.
        const double Excess=Speed2-Gravity*Width*Width/Bend;
        // Split only the excess head. The separated tip and the
        // horizontal run share one speed budget at release.
        const double Height=FMath::Min3(.5*Excess/(2.*Gravity),.38*H[i],double(Width));
        if(Height<=.14*Width) continue;
        Peaks.Add({Root,Axis,Speed,FMath::Sqrt(2.*Gravity*Height),.62*Width+.59*Height,FMath::Min(Down,Height)});
    }
    // A broad peak consumes a single strip. Give newly separating
    // crests priority over incidental spray without adding slots.
    Peaks.Sort([](const FRelease& A,const FRelease& B) {
        return A.Speed*A.Lift*A.Lift>B.Speed*B.Lift*B.Lift;
    });
    int Added=0;
    for(const auto& Peak:Peaks) {
        if(Added==3||Breakers.Num()>=BreakerLimit) break;
        if(Breakers.ContainsByPredicate([&](const FBreaker& Other) {
            // Only another liquid strip occupies this source across
            // its full span. Spray can be far below the same plan point.
            // BreakSurface still rejects a launch at the same 3D site.
            if(Other.FeedDepth<=0.f||Other.HalfWidth<.5f*Width) return false;
            if(V::DistSquared2D(Peak.Root,Other.Foot+Other.Flow*Other.Age)>=FMath::Square(Other.HalfWidth+Peak.Radius)) return false;
            // The moving root belongs to its original feed. Match the
            // last attached row of DrawBreakers, even when the next
            // pressure peak arrives at a different speed or width.
            return Other.Age<=Other.Pulse(Other.Throw.Size());
        })) continue;
        // A converging stream has already lifted the surface layer.
        // Spend horizontal kinetic energy only on the missing part of
        // the launch head. A falling or flat layer supplies none.
        const double IncomingLift=FMath::Clamp(PeelRise(Peak.Root,Peak.Depth),0.,Peak.Lift);
        const V Run=Peak.Axis*FMath::Sqrt(Peak.Speed*Peak.Speed-Peak.Lift*Peak.Lift+IncomingLift*IncomingLift);
        // Returning to the launch elevation can leave a fast lip
        // metres above the receiving water. Follow the descending
        // arc until it meets that film, retaining the incident speed.
        // Curl tests earlier contacts as the wave travels.
        double Duration=2.*Peak.Lift/Gravity;
        for(int Pass=0;Pass<3;++Pass) {
            const V Arrival=Peak.Root+Run*Duration;
            const int Under=CellAt(Arrival);
            if(Under<0) break;
            const double Drop=Peak.Root.Z-SurfaceZ(Arrival-Origin,Under);
            if(Drop<=0.) break;
            const double Landing=(Peak.Lift+FMath::Sqrt(Peak.Lift*Peak.Lift+2.*Gravity*Drop))/Gravity;
            if(Landing<=Duration) break;
            Duration=Landing;
        }
        if(!ClearCrestRun(*this,Peak.Root,Run,Duration,(Up^Peak.Axis)*(FilmSpan*Peak.Radius))) continue;
        const int Before=Breakers.Num();
        BreakSurface(Peak.Root,Run*.42,Run*.58+Up*Peak.Lift,float(Peak.Radius));
        if(Breakers.Num()>Before) {
            auto& Face=Breakers.Last();
            Face.FeedDepth=float(Peak.Depth);
            Face.SupplyLine.Emplace();
            Face.Life=float(Duration);
            // The crest can run across a hollow beside a swimmer or
            // log. Only the exposed column can leave the water there.
            // Neither edge may draw more head than the source.
            double ForwardSpeed[2]{};
            const int SourceCell=CellAt(Peak.Root);
            bool Distinct=true;
            for(int j=0;j<2;++j) {
                const V From=Peak.Root+(Up^Peak.Axis)*(j?Peak.Radius:-Peak.Radius);
                const V To=From+Peak.Axis*Width;
                const int Start=CellAt(From),End=CellAt(To);
                Distinct&=Start!=SourceCell;
                const double Bottom=Peak.Root.Z-Peak.Depth;
                double Level=Bottom,Column=0.;
                if(Start>=0&&End>=0&&H[Start]>.7f) {
                    Level=FMath::Clamp(SurfaceZ(From-Origin,Start),Bottom,Peak.Root.Z);
                    const double Pool=FMath::Max(Bottom,SurfaceZ(To-Origin,End));
                    Column=FMath::Clamp(Level-Pool,0.,FMath::Min(Peak.Depth,double(H[Start])));
                    ForwardSpeed[j]=FMath::Max(0.,(V(Qx[Start],Qy[Start],0.)|Peak.Axis)/H[Start]);
                }
                Face.Inlet[j]={float(Peak.Root.Z-Level),float(Column/Peak.Depth)};
            }
            Face.BankShear=float(FMath::Clamp((ForwardSpeed[1]-ForwardSpeed[0])/Peak.Speed,-1.,1.));
            // Shear alone loses the current common to both shoulders.
            // Reserve the largest allowed sideways speed, then solve
            // |Flow + q Throw|^2 for the slower bank. A shallower inlet
            // can still reduce lift. Never borrow the centre sample twice.
            if(Distinct&&Face.Inlet[0].Head>0.f&&Face.Inlet[1].Head>0.f) {
                const double Common=FMath::Min3(Peak.Speed,ForwardSpeed[0],ForwardSpeed[1]);
                const double Out=(FilmSpan-1.)*Face.HalfWidth/Face.Life;
                const double Budget=Common*Common-Out*Out-Face.Flow.SizeSquared();
                if(Budget>0.) {
                    const double Along=Face.Flow|Face.Throw;
                    const double Scale=Budget/(Along+FMath::Sqrt(Along*Along+Face.Throw.SizeSquared()*Budget));
                    Face.SharedHead=float(FMath::Min(1.,Scale*Scale));
                }
            }
            ++Added;
        }
    }
}

// Crossings from both sides of the sheet and independent misses.
// Read the velocity change back from the published leading knots.
bool CheckWaveMeet(UProceduralMeshComponent* Sheet)
{
    if(!Sheet) return false;
    extern bool CheckCrestEntryEnergy();
    bool Good=CheckCrestEntryEnergy();
    for(int Rate:{24,120}) for(int Sign:{1,-1}) for(int Mode:{0,1,2,3,4}) {
        FFlood Pool;
        Pool.Sheet=Sheet;
        Pool.H.Init(115.f,FFlood::Cells);
        Pool.Bed.Init(0.f,FFlood::Cells);
        Pool.Qx=Pool.Qy=Pool.Froth=Pool.Bed;
        const double Water=Pool.Volume();
        auto& Strips=Pool.Breakers;
        Strips.SetNum(2);
        const int Older=Sign<0?1:0;
        auto& A=Strips[Older];
        auto& B=Strips[1-Older];
        A.Foot=Up*(191.713-(Mode==2?25.:0.));
        B.Foot=V(273.*Sign,(Mode==1?-280.:-91.)*Sign,168.298);
        const V X=V(773.8669,-88.5865,0.)*Sign,Y=V(714.3441,-98.1288,0.)*Sign;
        A.Flow=X*.42; A.Throw=X*.58+Up*209.4705;
        B.Flow=Y*.42; B.Throw=Y*.58+Up*355.203;
        A.Age=11.f/24; A.Life=.870703f; A.Phase=-6.242f; A.HalfWidth=69.6281f; A.FeedDepth=22.3867f;
        B.Age=.125f; B.Life=1.051042f; B.Phase=-3.6846f; B.HalfWidth=94.3995f; B.FeedDepth=37.5708f;
        A.Inlet[1]={14.002f,.3745f}; B.Inlet[0].Head=.6686f; B.Inlet[1]={10.965f,.7081f};
        if(Mode>=3) {
            // The rising centre crosses the descending flank in the
            // next 1/24 s. The falling tip is well past the younger
            // sheet. Move the younger release to the next lane to miss.
            A.Foot=Up*264.686;
            B.Foot=V(273.*Sign,(Mode==4?320.:0.)*Sign,233.038);
            const V RunA=V(681.6026,-162.5524,0.)*Sign,RunB=V(710.7731,-121.3866,0.)*Sign;
            A.Flow=RunA*.42; A.Throw=RunA*.58+Up*353.1616;
            B.Flow=RunB*.42; B.Throw=RunB*.58+Up*253.8361;
            A.Age=16.f/24; A.Life=1.171296f; A.Phase=-.57671f; A.HalfWidth=93.9642f; A.FeedDepth=41.3598f;
            B.Age=4.f/24; B.Life=.86876f; B.Phase=2.033f; B.HalfWidth=75.8156f; B.FeedDepth=21.3877f;
            A.Inlet[0]={20.8558f,.495742f}; A.Inlet[1]={9.4657f,.771124f}; A.BankShear=-.06064f;
            B.Inlet[0]={}; B.Inlet[1]={2.7526f,.8713f}; B.BankShear=-.0177f;
        }
        const bool Crossing=Mode==0||Mode==3;
        A.SupplyLine.Emplace(); B.SupplyLine.Emplace();
        FFlood::FReturnAir Credits;
        constexpr int Bands=FFlood::FBreaker::Bands;
        double Sum=0.,Work=0.,Shift[2]{},Earlier[2]{},Clock[2]{};
        for(int i=1;i<=Rate/8;++i) {
            Pool.Curl(1.f/Rate,&Credits);
            if(i!=Rate/12&&i!=Rate/8) continue;
            if(Strips.Num()!=2||Credits.Num()!=0||Pool.Froth!=Pool.Bed||!Pool.Bows.IsEmpty()) return false;
            Pool.DrawBreakers();
            const auto* Mesh=Sheet->GetProcMeshSection(2);
            if(!Mesh||!Mesh->ProcVertexBuffer.IsValidIndex(2*FilmRows*Bands-1)) return false;
            for(int k:{0,1}) {
                const auto& L=Strips[k];
                const V Free=L.Foot+(L.Flow+L.Throw-Up*(.5*Pool.Gravity*L.Age))*L.Age;
                const auto& Knot=Mesh->ProcVertexBuffer[((k+1)*FilmRows-1)*Bands+Bands/2];
                Shift[k]=Knot.Position.Z-Free.Z;
                Good&=V::DistSquared2D(Knot.Position,Free)<.0001&&Knot.Color.A>0;
                if(!Crossing) { Good&=FMath::Abs(Shift[k])<.001; continue; }
                if(i==Rate/12) { Earlier[k]=Shift[k]; Clock[k]=L.Age; continue; }
                // Two observations recover the change of velocity, the
                // encounter time and the mass under its linear taper.
                const double Change=(Shift[k]-Earlier[k])/(L.Age-Clock[k]);
                if(FMath::Abs(Change)<.001) { Good=false; continue; }
                const double At=L.Age-Shift[k]/Change;
                // Recover the highest point reached before or after contact
                // from the two measured tip positions. Only descent from
                // that point rolls the remaining bubbles down the face.
                const double Apex=L.Throw.Z/Pool.Gravity;
                const double Top=At>Apex?Apex:FMath::Max(At,Apex+Change/Pool.Gravity);
                const double Rise=Top*(L.Throw.Z-.5*Pool.Gravity*Top)+Change*FMath::Max(0.,Top-At);
                if(Rise<=0.) return false;
                const double Fall=L.Age>Top?FMath::Clamp(1.-(Knot.Position.Z-L.Foot.Z)/Rise,0.,1.):0.;
                const double Flux=FMath::Min(1.,L.Throw.Z/L.Throw.Size2D());
                const double Red=255.*FMath::Lerp(Flux,1.,FMath::SmoothStep(0.,1.,FMath::Sqrt(Fall)));
                UE_LOG(LogTemp,Display,TEXT("Joined roll %d Hz sign %d mode %d older %d drop %.4f red %d expected %.2f"),
                    Rate,Sign,Mode,int(k==Older),Fall,int(Knot.Color.R),Red);
                Good&=FMath::Abs(Knot.Color.R-Red)<=1.01;
                const double Active=k==Older?At-L.Throw.Z/Pool.Gravity:At;
                const double Depth=L.FeedDepth*(2.+L.Inlet[0].Head+L.Inlet[1].Head)*.25;
                const double Span=FMath::Min(2.*L.HalfWidth/L.Throw.Size(),Active);
                const double Mass=L.HalfWidth*Depth*L.Throw.Size()*Span;
                Good&=Active>0.&&At<Clock[k];
                Clock[k]=L.Age-At;
                Sum+=Mass*Change;
                Work+=Mass*Change*(L.Throw.Z-Pool.Gravity*(At-Span/3.)+Change/3.);
            }
        }
        if(Crossing) {
            // Recover each leading lane's actual velocity from the published
            // strip and the same release with the meeting term removed.
            double Z[2][Bands],Span[2];
            auto Height=[&](int k,int x) {
                return Sheet->GetProcMeshSection(2)->ProcVertexBuffer[((k+1)*FilmRows-1)*Bands+x].Position.Z;
            };
            for(int k:{0,1}) {
                for(int x=0;x<Bands;++x) Z[k][x]=Height(k,x);
                Span[k]=Strips[k].MetFeed;
                Strips[k].MetFeed=0.;
            }
            Pool.DrawBreakers();
            double Excess=0.,Balance=0.,Impulse=0.;
            for(int k:{0,1}) {
                auto& L=Strips[k];
                L.MetFeed=Span[k];
                if(Clock[k]<=0.) return false;
                for(int x=0;x<Bands;++x) {
                    const double S=2.*x/(Bands-1)-1.;
                    const auto& Edge=L.Inlet[S>0.?1:0];
                    const double Bank=FMath::SmoothStep(.0,1.,FMath::Abs(S));
                    const double Head=1.-Bank*(1.-Edge.Head);
                    const double Free=Height(k,x);
                    const double Change=(Z[k][x]-Free)/Clock[k];
                    const double Before=(Free-L.Foot.Z+Bank*Edge.Drop)/L.Age+Pool.Gravity*(Clock[k]-.5*L.Age);
                    const double SignOfLoad=k==Older?1.:-1.;
                    const double Available=FMath::Max(.0,-SignOfLoad*Before);
                    Excess=FMath::Max3(Excess,-SignOfLoad*Change,SignOfLoad*Change-Available);
                    const double Mass=L.HalfWidth*L.FeedDepth*L.Throw.Size()*Span[k]*Head*
                        ((x==0||x==Bands-1)?.5:1.)/(Bands-1);
                    Balance+=Mass*Change;
                    Impulse+=Mass*FMath::Abs(Change);
                }
            }
            UE_LOG(LogTemp,Display,TEXT("Water lanes %d sign %d mode %d excess %.5f cm/s balance %.8f"),
                Rate,Sign,Mode,Excess,Balance/FMath::Max(1.,Impulse));
            Good&=Excess<.001&&Impulse>0.&&FMath::Abs(Balance)<.00001*Impulse;
        }
        if(Mode==3) Good&=Clock[0]>1./12.&&Clock[0]<1./8.;
        Good&=!Crossing||(Shift[Older]>0.&&Shift[1-Older]<0.&&FMath::Abs(Clock[1]-Clock[0])<.0001&&
            FMath::Abs(Sum)<1.&&Work<0.);
        for(int i=0;i<Rate;++i) Pool.Curl(1.f/Rate,&Credits);
        UE_LOG(LogTemp,Display,TEXT("Water meeting %d Hz sign %d mode %d dz %.4f %.4f balance %.6f work %.3f credits %d"),
            Rate,Sign,Mode,Shift[Older],Shift[1-Older],Sum,Work,Credits.Num());
        Good&=Credits.Num()==2&&Pool.Volume()==Water&&Strips.IsEmpty()&&Pool.FallingFilm.IsEmpty();
    }
    return Good;
}

// The same pressure knot was offered again four frames after the
// 713.8 cm/s release. PeelCrests runs after the old parcel advances,
// so its age at the next offer includes the original launch interval.
bool CheckCrestFeedWindow()
{
    bool Good=true;
    for(int Rate:{24,60,120}) for(int Sign:{-1,1}) for(int Mode:{0,1,2,3,4}) {
        FFlood Pool;
        constexpr int From=FFlood::Source;
        Pool.H.Init(93.f,FFlood::Cells);
        Pool.Bed.Init(0.f,FFlood::Cells);
        Pool.Qx=Pool.Qy=Pool.Bed;
        auto Offer=[&](int Cell,float Rise,float Run) {
            Pool.H[Cell]=Rise/.38f;
            Pool.Qx[Cell]=Sign*Pool.H[Cell]*FMath::Sqrt(Run*Run+2.f*Pool.Gravity*Rise);
        };
        Offer(From,40.24f,713.8f);
        Pool.PeelCrests();
        const int Ticks=Mode<3?FMath::CeilToInt(Rate*5./24.):Rate/3;
        for(int j=0;j<Ticks;++j) Pool.Curl(1.f/Rate);
        if(Pool.Breakers.Num()!=1) return false;
        const auto Prior=Pool.Breakers[0];
        const double Feed=2.*Prior.HalfWidth/Prior.Throw.Size();
        const int Cell=From+(Mode==1?Sign:Mode==2?2*FFlood::N:0);
        const double Gap=V::Dist2D(Pool.AtCell(Cell),Prior.Foot+Prior.Flow*Prior.Age);
        const int Droplets=Pool.Sprays.Num();
        Pool.H[From]=93.f;
        Pool.Qx[From]=0.f;
        Offer(Cell,45.95f,750.5f);
        if(Mode==4) {
            // A slower current cannot prolong the old feed either.
            Pool.H[Cell]=220.f;
            Pool.Qx[Cell]=330.f*Sign*Pool.H[Cell];
        }
        const double Water=Pool.Volume();
        const float Momentum=Pool.Qx[Cell];
        Pool.PeelCrests();
        const bool NewSource=Mode>=2;
        UE_LOG(LogTemp,Display,TEXT("Crest feed %d Hz sign %d case %d age %.4f feed %.4f gap %.2f strips %d spray %d"),
            Rate,Sign,Mode,Prior.Age,Feed,Gap,Pool.Breakers.Num(),Pool.Sprays.Num()-Droplets);
        Good&=(Prior.Age<Feed)==(Mode<3)&&FMath::Abs(Prior.HalfWidth-80.1616)<.002&&
            FMath::Abs((Prior.Flow+Prior.Throw).Size2D()-713.8)<.01&&
            Pool.Breakers.Num()==1+int(NewSource)&&Droplets==8&&Pool.Sprays.Num()==Droplets+(NewSource?8:0)&&
            Pool.Breakers[0].Foot==Prior.Foot&&Pool.Breakers[0].Age==Prior.Age&&
            Pool.Volume()==Water&&Pool.Qx[Cell]==Momentum;
    }
    return Good;
}

// Compare the near bank's 107 cm launch and a rising supply with the
// same leading parcel. Read the actual strip after the feed has closed,
// then let the receiver overtake all water at the old release level.
bool CheckMovingFeed(UProceduralMeshComponent* Sheet)
{
    if(!Sheet) return false;
    bool Good=true;
    // Two struck noses, one empty strip. The eye is at world zero,
    // above a flat receiver. A horizontal ray through the exposed
    // column must meet a front. Air below it must remain open.
    for(int Sign:{-1,1}) for(int Mode:{0,1,2,3,4,5,6}) {
        using FLip=FFlood::FBreaker;
        constexpr int Bands=FLip::Bands,Span=FLip::Rows*Bands;
        const V Along(Sign,0.,0.),Side=Up^Along;
        FFlood Pool;
        Pool.Sheet=Sheet;
        Pool.Origin=Along*(Mode==4?600.:-600.);
        if(Mode==6) Pool.Origin=-Along*(.25*774.6+5.)-Side*300.;
        FLip A{};
        A.Foot=Pool.Origin+Up*(106.977-324.);
        A.Flow=Along*(.42*774.6);
        A.Throw=Along*(.58*774.6)+Up*237.0064;
        A.Age=.25f; A.Life=.7679557f; A.Phase=-2.27826f;
        A.HalfWidth=73.3289f; A.FeedDepth=Mode==3?0.f:28.6592f;
        A.MetFeed=A.MetAt=.124; A.KickZ=A.MeanKickZ=-115.48;
        A.SupplyLine.Emplace();
        for(float& Change:A.SupplyLine->Braking) Change=float(A.KickZ);
        const double Gap=Mode==1?4.633:Mode==2?-11.15:29.647;
        const double Level=A.TipAt(A.Age,Pool.Gravity).Z-Gap;
        Pool.Bed.Init(-324.f,FFlood::Cells);
        Pool.H.Init(float(Level+324.),FFlood::Cells);
        Pool.Qx.Init(0.f,FFlood::Cells);
        Pool.Qy=Pool.Froth=Pool.Qx;
        const auto Still=Pool.Qx;
        const double Water=Pool.Volume();
        Pool.Breakers.Add(A); Pool.Breakers.Add(A);
        Pool.Breakers[0].Foot-=Side*120.;
        Pool.Breakers[1].Foot+=Side*120.;
        const int Used=FFlood::BreakerLimit-int(Mode!=5);
        for(int k=2;k<Used;++k)
            Pool.Breakers.Add({Pool.Origin-Along*800.+Up*(-115.),V::ZeroVector,Along*230.+Up*410.,38.f,.13f,.84f,0.f});
        Pool.DrawBreakers();
        const auto* Mesh=Sheet->GetProcMeshSection(2);
        if(!Mesh||Mesh->ProcVertexBuffer.Num()!=Span*FFlood::BreakerLimit) return false;
        const auto& Nodes=Mesh->ProcVertexBuffer;
        const auto& Faces=Mesh->ProcIndexBuffer;
        for(int Bank:{0,1}) {
            const int Tip=(Bank+1)*Span-Bands+Bands/2;
            const auto& Lead=Nodes[Tip];
            const V P=Lead.Position,Run=P-Nodes[Tip-Bands].Position;
            const V Across=Nodes[Tip+1].Position-Nodes[Tip-1].Position;
            if(Mode==6) {
                // Both banks straddle the silhouette. The knot's average
                // points at the eye but its negative neighbour turns away.
                const V View=-Pool.Origin-P;
                const V Left=P-Nodes[Tip-1].Position,Right=Nodes[Tip+1].Position-P;
                int Fitted=0;
                for(int i=Used*Span;i<Nodes.Num();++i)
                    if(Nodes[i].Color.A&&Nodes[i].Position.Equals(Nodes[Tip+2].Position,.001)) ++Fitted;
                Good&=((Across^Up)|View)>0.&&((Left^Up)|View)<0.&&((Right^Up)|View)>0.&&Fitted==1;
            }
            const double Offer=A.Throw.Size()*A.Age*4.*A.HalfWidth/((FLip::Rows-1)*(Bands-1));
            const double Share=FMath::Min(1.,Offer/(Run^Across).Size());
            const double Air=Lead.Color.R/255.,Fill=FMath::Lerp(1.,Share,Air);
            const double Depth=FMath::Clamp(P.Z-Level,0.,A.FeedDepth*Share/Fill);
            const double HalfRun=.5*(Run|(Across^Up).GetSafeNormal());
            const bool Due=Mode<2;
            int Cut=0,Below=0,Bridge=0,Seam=0;
            for(int t=0;t<Faces.Num();t+=3) {
                if(Faces[t]<uint32(Used*Span)) continue;
                const auto& L=Nodes[Faces[t]];
                const auto& M=Nodes[Faces[t+1]];
                const auto& N=Nodes[Faces[t+2]];
                if(!L.Color.A&&!M.Color.A&&!N.Color.A) continue;
                auto Hit=[&](V At) {
                    V Point,Normal;
                    return FMath::SegmentTriangleIntersection(At-Along*3.,At+Along*3.,L.Position,M.Position,N.Position,Point,Normal);
                };
                Cut+=Hit(P+Side*.13-Up*(.47*Depth));
                Below+=Hit(P+Side*.13-Up*(Depth+1.));
                Bridge+=Hit(P-Side*(Bank?120.:-120.)-Up*(.47*Depth));
            }
            for(int i=Used*Span;i<Nodes.Num();++i) if(Nodes[i].Color.A&&Nodes[i].Position.Equals(P,.001)) {
                const auto& Film=Nodes[i];
                const double Chord=FMath::Min(Depth,HalfRun);
                const double Ink=Fill*(1.-FMath::Exp2(-Chord*(.0098+.011*Air+.62*Air*Air)));
                Good&=FMath::Abs(Film.UV2.Y-Ink)<.00001&&FMath::Abs(Film.UV2.X-Fill*(1.-FMath::Exp2(-Chord*.0098)))<.00001&&
                    FMath::Abs(Film.Color.A-255.*Ink)<1.01&&Film.UV0.Equals(Lead.UV0,.0001)&&Film.Color.R==Lead.Color.R;
                ++Seam;
            }
            UE_LOG(LogTemp,Display,TEXT("Crest end sign %d mode %d bank %d exposed %.3f half %.3f seam %d cuts %d below %d bridge %d"),
                Sign,Mode,Bank,Depth,HalfRun,Seam,Cut,Below,Bridge);
            Good&=P.Equals(Pool.Breakers[Bank].TipAt(A.Age,Pool.Gravity)-Pool.Origin,.001)&&
                (!Due||(Depth>4.5&&HalfRun>1.&&Lead.Color.A>0))&&Seam==int(Due)&&Cut==int(Due)&&!Below&&!Bridge;
        }
        Good&=Pool.Volume()==Water&&Pool.Qx==Still&&Pool.Qy==Still&&Pool.Froth==Still&&
            Pool.Breakers.Num()==Used&&Pool.Bows.IsEmpty()&&Pool.Sprays.IsEmpty();
    }
    // Same 40 cm drop across three columns. Equal forward currents
    // have zero shear, just like still or retreating water.
    for(int Rate:{24,60,120}) for(int Sign:{-1,1}) {
        V Quiet[2]{},Tip{};
        for(int Current:{0,-640,640}) {
            FFlood Lane;
            Lane.Sheet=Sheet;
            Lane.H.Init(210.f,FFlood::Cells);
            Lane.Bed.Init(0.f,FFlood::Cells);
            Lane.Qx=Lane.Qy=Lane.Froth=Lane.Bed;
            for(int j:{-1,0,1}) {
                const int Cell=FFlood::Source+j*FFlood::N;
                Lane.H[Cell]=250.f;
                Lane.Qx[Cell]=Sign*(j?Current:650)*Lane.H[Cell];
            }
            const double Before=Lane.Volume();
            const auto Flow=Lane.Qx;
            Lane.PeelCrests();
            for(int n=0;n<Rate/4;++n) Lane.Curl(1.f/Rate);
            if(Lane.Breakers.Num()!=1) return false;
            const auto& Arc=Lane.Breakers[0];
            Lane.DrawBreakers();
            const auto* Mesh=Sheet->GetProcMeshSection(2);
            constexpr int Bands=FFlood::FBreaker::Bands,Mid=(FilmRows-1)*Bands+Bands/2;
            if(!Mesh||!Mesh->bSectionVisible||!Mesh->ProcVertexBuffer.IsValidIndex(Mid+4)) return false;
            const auto& Centre=Mesh->ProcVertexBuffer[Mid];
            if(!Current) Tip=Centre.Position;
            Good&=Centre.Color.A>0&&Centre.Position.Equals(Tip,.001)&&Arc.Foot.Equals(Up*250.,.001)&&
                Lane.Qx==Flow&&Lane.Qy==Lane.Bed&&Lane.Volume()==Before&&Lane.Bows.IsEmpty();
            // Trace two visible leading knots to their inlets, undoing
            // gravity. Even at maximum allowed spread the common current
            // can still carry the rest of its speed down the face.
            const double Out=.72*Arc.HalfWidth/Arc.Life;
            double Speed[2]{};
            for(int j=0;j<2;++j) {
                const int Offset=j?4:-4;
                const auto& Knot=Mesh->ProcVertexBuffer[Mid+Offset];
                const V From=Arc.Foot+V(0.,Sign*Offset*double(Arc.HalfWidth)/(Bands/2),0.);
                const V Launch=(Knot.Position-From)/Arc.Age+Up*(.5*Lane.Gravity*Arc.Age);
                Speed[j]=Launch.Size();
                if(!Current) Quiet[j]=Launch;
                Good&=Knot.Color.A>0&&Launch.X*Sign>0.&&Launch.Z>0.&&
                    (Current>0?(FMath::Square(Launch.X)+FMath::Square(Launch.Z)+Out*Out>=640.*640.-1.&&
                        Speed[j]<=640.001&&Speed[j]>Quiet[j].Size()):Launch.Equals(Quiet[j],.001));
            }
            UE_LOG(LogTemp,Display,TEXT("Common bank %d Hz sign %d current %d launch %.3f %.3f cm/s spread bound %.3f"),
                Rate,Sign,Current,Speed[0],Speed[1],Out);
        }
    }
    for(int Rate:{24,60,120}) for(int Sign:{-1,1}) for(int Mode:{0,1,2}) {
        FFlood Pool;
        Pool.Sheet=Sheet;
        constexpr int From=FFlood::Source,Bands=FFlood::FBreaker::Bands;
        Pool.H.Init(70.43f,FFlood::Cells);
        Pool.Bed.Init(0.f,FFlood::Cells);
        Pool.Qx=Pool.Qy=Pool.Froth=Pool.Bed;
        Pool.H[From]=106.84f;
        Pool.H[From-Sign]=128.45f;
        Pool.Qx[From]=Sign*810.19f*Pool.H[From];
        Pool.PeelCrests();
        if(Pool.Breakers.Num()!=1) return false;
        const auto First=Pool.Breakers[0];
        const double Feed=2.*First.HalfWidth/First.Throw.Size();
        constexpr float Receiver=113.f;
        const double Landing=(First.Throw.Z+FMath::Sqrt(First.Throw.Z*First.Throw.Z-
            2.*Pool.Gravity*(Receiver-First.Foot.Z)))/Pool.Gravity;
        const float Dt=1.f/Rate;
        const int Look=Rate*5/12;
        const bool Raised=Mode==1;
        double RowLift=0.,TipError=0.,Most=0.;
        int Hit=0;
        for(int n=1;n<=Rate/2;++n) {
            // The incident column climbs at 70 cm/s. A stationary
            // shoulder and a slower current cannot lift this arc.
            const double Age=(n-1.)/Rate;
            const int Mouth=Pool.CellAt(First.Foot+First.Flow*Age);
            for(int j=-1;j<=6;++j) {
                const int Cell=From+Sign*j;
                Pool.H[Cell]=j>=3?(Age>=.45?134.5f:Receiver):70.43f;
                if(Cell==Mouth) Pool.H[Cell]=float(First.Foot.Z+(Mode?70.*Age:0.));
                Pool.Qx[Cell]=j>=3?0.f:Sign*(Mode==2?300.f:830.f)*Pool.H[Cell];
            }
            Pool.Curl(Dt);
            if(!Hit&&Pool.Breakers.IsEmpty()) Hit=n;
            if(n!=Look) continue;
            Pool.DrawBreakers();
            const auto* Strip=Sheet->GetProcMeshSection(2);
            if(!Strip||!Strip->bSectionVisible||!Strip->ProcVertexBuffer.IsValidIndex(9*Bands-1)) return false;
            for(int r:{4,6,8}) {
                const double Shed=Feed*(1.-r/8.),Fly=n*double(Dt)-Shed;
                const V Arc=First.Foot+First.Flow*(n*double(Dt))+(First.Throw-Up*(.5*Pool.Gravity*Fly))*Fly;
                const V Delta=Strip->ProcVertexBuffer[r*Bands+Bands/2].Position-Arc;
                if(r==4) RowLift=Delta.Z;
                if(r==8) TipError=Delta.Size();
                Most=FMath::Max(Most,(Delta-Up*(Raised?70.*Shed:0.)).Size());
            }
        }
        Pool.DrawBreakers();
        const auto* Return=Sheet->GetProcMeshSection(2);
        const int Mid=4*Bands+Bands/2;
        const int Visible=Return&&Return->bSectionVisible&&Return->ProcVertexBuffer.IsValidIndex(Mid)?
            int(Return->ProcVertexBuffer[Mid].Color.A):0;
        const bool Tail=Pool.FallingFilm.Num()==1;
        double Air=0.;
        for(float Dose:Pool.Froth) Air+=Dose;
        const auto HeldAir=Pool.Froth;
        Pool.Curl(.5f);
        UE_LOG(LogTemp,Display,TEXT("Moving feed %d Hz sign %d mode %d feed %.4f lift %.3f tip %.5f error %.4f hit %d tail %d mid %d air %.4f"),
            Rate,Sign,Mode,Feed,RowLift,TipError,Most,Hit,int(Tail),Visible,Air);
        Good&=Most<.01&&TipError<.001&&FMath::Abs(Feed-.287)<.003&&Hit==FMath::CeilToInt(Rate*Landing)&&
            Tail==Raised&&(Visible>0)==Raised&&Pool.Bows.Num()==2&&FMath::Abs(Air-.87)<.0001&&
            Pool.Froth==HeldAir&&Pool.FallingFilm.IsEmpty();
    }
    // The 776 cm/s launch met falling water 125 ms after release.
    // Stop only the emitted part. A later parcel still follows its
    // own full arc, even after the leading tip's shorter fall.
    for(int Rate:{24,60,120}) for(int Sign:{1,-1}) {
        FFlood Pool;
        Pool.Sheet=Sheet;
        constexpr float Level=110.f;
        Pool.H.Init(Level,FFlood::Cells);
        Pool.Bed.Init(0.f,FFlood::Cells);
        Pool.Froth=Pool.Qx=Pool.Qy=Pool.Bed;
        const double Volume=Pool.Volume();
        FFlood::FBreaker Lip{};
        Lip.Foot=Up*106.84;
        Lip.Flow=V(Sign*776.2*.42,0.,0.);
        Lip.MetFeed=Lip.MetAt=.1251;
        Lip.Throw=V(Sign*776.2*.58,0.,Pool.Gravity*Lip.MetAt+109.65);
        constexpr int Bands=FFlood::FBreaker::Bands;
        Lip.KickZ=-109.65;
        // A single centre lane has one panel of the flat column.
        Lip.MeanKickZ=Lip.KickZ/(Bands-1);
        Lip.HalfWidth=72.7f; Lip.FeedDepth=27.53f;
        Lip.Age=.25f; Lip.Life=float(2.*Lip.Throw.Z/Pool.Gravity);
        Lip.SupplyLine.Emplace();
        Lip.SupplyLine->Braking[Bands/2]=float(Lip.KickZ);
        Pool.Breakers.Add(Lip);
        const double Top=Lip.Foot.Z+Lip.MetAt*(Lip.Throw.Z-.5*Pool.Gravity*Lip.MetAt);
        const double Hit=Lip.MetAt+FMath::Sqrt(2.*(Top-Level)/Pool.Gravity);
        const double Returned=FMath::CeilToInt(Hit*Rate)/double(Rate);
        // Only the middle of the measured front was stopped. Recover
        // the adjacent launch speeds from the last free top edge and
        // predict each height under gravity without using the draw law.
        constexpr int Nose=(FilmRows-1)*Bands+Bands/2;
        Pool.DrawBreakers();
        const auto* Initial=Sheet->GetProcMeshSection(2);
        if(!Initial||!Initial->bSectionVisible||!Initial->ProcVertexBuffer.IsValidIndex(Nose+1)) return false;
        double FlankLift[2];
        for(int q=0;q<2;++q) {
            const auto& Vtx=Initial->ProcVertexBuffer[Nose+2*q-1];
            Good&=Vtx.Color.A>0&&Vtx.UV2.Y>0.;
            FlankLift[q]=(Vtx.Position.Z-Lip.Foot.Z)/Lip.Age+.5*Pool.Gravity*Lip.Age;
        }
        FFlood::FReturnAir Credits;
        for(int n=Rate/4+1;n<=Rate*7/12;++n) {
            Pool.Curl(1.f/Rate,&Credits);
            // At 24 Hz, samples 8..10 are still aloft. Both neighbours
            // have reached the same flat pool by sample 11.
            if(n>=Rate/3&&n<=(11*Rate+23)/24) {
                Pool.DrawBreakers();
                const auto* Strip=Sheet->GetProcMeshSection(2);
                if(!Strip||!Strip->bSectionVisible||!Strip->ProcVertexBuffer.IsValidIndex(Nose+1)) return false;
                const auto& Front=Strip->ProcVertexBuffer[Nose];
                Good&=Pool.Breakers.IsEmpty()&&Pool.FallingFilm.Num()==1&&Credits.Num()==1&&
                    Front.Position.Z<Level&&Front.Color.A==0&&Front.UV2.IsZero();
                const double T=double(n)/Rate;
                for(int q=0;q<2;++q) {
                    const auto& Side=Strip->ProcVertexBuffer[Nose+2*q-1];
                    const double Gap=Lip.Foot.Z+T*(FlankLift[q]-.5*Pool.Gravity*T)-Level;
                    if(Rate==24||n==Rate/3||n==(11*Rate+23)/24)
                        UE_LOG(LogTemp,Display,TEXT("Front flank %d Hz sign %d step %d side %d gap %.3f cover %d film %.4f"),
                            Rate,Sign,n,q,Gap,int(Side.Color.A),Side.UV2.Y);
                    Good&=FMath::Abs(Side.Position.Z-Level-Gap)<.01&&
                        (Side.Color.A>0)==(Gap>0.)&&(Side.UV2.Y>0.)==(Gap>0.);
                    if(n<=5*Rate/12) Good&=Gap>7.;
                    if(n==(11*Rate+23)/24) Good&=Gap<-.5;
                }
                // A returning strip has no separate cap in a spare slot.
                for(int j=FilmRows*Bands;j<Strip->ProcVertexBuffer.Num();++j)
                    Good&=Strip->ProcVertexBuffer[j].Color.A==0&&Strip->ProcVertexBuffer[j].UV2.IsZero();
            }
            if(n!=Rate/2&&n!=Rate*7/12) continue;
            Pool.DrawBreakers();
            const auto* Mesh=Sheet->GetProcMeshSection(2);
            const int Row=n==Rate/2?4:3;
            const double Shed=(1.-Row/8.)*2.*Lip.HalfWidth/Lip.Throw.Size();
            const double Time=double(n)/Rate-Shed;
            const double Z=Lip.Foot.Z+Time*(Lip.Throw.Z-.5*Pool.Gravity*Time);
            const bool Present=Pool.FallingFilm.Num()==1&&Mesh&&Mesh->bSectionVisible&&
                Mesh->ProcVertexBuffer.IsValidIndex(FilmRows*Bands-1);
            const int Mid=Row*Bands+Bands/2;
            const int Cover=Present?Mesh->ProcVertexBuffer[Mid].Color.A:0;
            const int Tip=Present?Mesh->ProcVertexBuffer[(FilmRows-1)*Bands+Bands/2].Color.A:0;
            UE_LOG(LogTemp,Display,TEXT("Late parcel %d Hz sign %d row %d gap %.3f present %d cover %d tip %d credits %d"),
                Rate,Sign,Row,Z-Level,int(Present),Cover,Tip,Credits.Num());
            Good&=Shed>Lip.MetAt&&Time>Returned&&Z>Level+8.&&Present&&Cover>0&&Tip==0&&
                FMath::Abs(Mesh->ProcVertexBuffer[Mid].Position.Z-Z)<.01&&
                FMath::Abs(Pool.FallingFilm[0].ReturnedAt-Returned)<.001;
        }
        Pool.Curl(.5f,&Credits);
        Good&=Credits.Num()==1&&Pool.Bows.Num()==2&&Pool.Volume()==Volume&&
            Pool.Breakers.IsEmpty()&&Pool.FallingFilm.IsEmpty();
        // Use the measured bank from the print test on the same flat
        // receiver. Brake one middle panel. The offset of a foam mark
        // must not open another airborne column over submerged knots.
        {
            FFlood Lane;
            Lane.Sheet=Sheet;
            Lane.H.Init(Level,FFlood::Cells);
            Lane.Bed.Init(0.f,FFlood::Cells);
            Lane.Froth=Lane.Qx=Lane.Qy=Lane.Bed;
            auto Arc=Lip;
            Arc.Foot=Up*106.977;
            Arc.Flow=V(Sign*325.3447,0.,0.);
            Arc.Throw=V(Sign*449.2856,0.,237.0064);
            Arc.HalfWidth=73.3289f;Arc.FeedDepth=28.6592f;
            Arc.Inlet[0]={15.0508f,.474836f};Arc.Inlet[1]={14.9387f,.477383f};
            Arc.BankShear=.083426f;Arc.Phase=-2.27826f;
            Arc.SharedHead=.78924197f;Arc.Life=.7679557f;
            Arc.MetAt=Arc.MetFeed=.124;
            Arc.KickZ=-115.48;
            Arc.MeanKickZ=Arc.KickZ*Arc.FeedDepth/(Arc.Column()*(Bands-1));
            Arc.SupplyLine->Braking[Bands/2]=float(Arc.KickZ);
            Lane.Breakers.Add(Arc);
            FFlood::FReturnAir Paid;
            for(int n=Rate/4+1;n<=Rate/3;++n) Lane.Curl(1.f/Rate,&Paid);
            Lane.DrawBreakers();
            const auto* Mesh=Sheet->GetProcMeshSection(2);
            if(Lane.FallingFilm.Num()!=1||!Mesh||!Mesh->bSectionVisible||
                !Mesh->ProcVertexBuffer.IsValidIndex(Nose+4)) return false;
            const auto& Middle=Mesh->ProcVertexBuffer[Nose];
            Good&=Middle.Position.Z<Level&&Middle.Color.A==0&&Middle.UV2.IsZero();
            FVector2D Rim[Bands];
            Arc.EntryRim(1./3.,Rim);
            for(int Side:{-1,1}) {
                const auto& Inner=Mesh->ProcVertexBuffer[Nose+Side];
                const auto& Outer=Mesh->ProcVertexBuffer[Nose+4*Side];
                const auto D=Outer.Position-Middle.Position;
                const auto& Edge=Rim[Bands/2+4*Side];
                // At |s|=2/3 the inlet interpolant is 20/27. Recover
                // the launch speed independently of the eased flight.
                const double Start=Arc.Foot.Z-Arc.Inlet[Side>0?1:0].Drop*(20./27.);
                const double Launch=3.*(Outer.Position.Z-Start)+Lane.Gravity/6.;
                const double Peak=Start+Launch*Launch/(2.*Lane.Gravity);
                UE_LOG(LogTemp,Display,TEXT("Bank return %d Hz sign %d side %d lag %.3f peak %.3f cover %d %d"),
                    Rate,Sign,Side,-Sign*D.X,Peak,int(Inner.Color.A),int(Outer.Color.A));
                Good&=FMath::Abs(Sign*D.X+16.7145)<.01&&FMath::Abs(Sign*D.Y-(Side>0?60.206:-61.964))<.01&&
                    FMath::Abs(Edge.X-Sign*D.Y)<.01&&FMath::Abs(Edge.Y-Sign*D.X)<.01&&
                    Inner.Position.Z>Level+7.&&Inner.Color.A>0&&Inner.UV2.Y>0.&&
                    Launch>0.&&Peak>Level-.5&&Peak<Level&&Outer.Position.Z<Level&&Outer.Color.A==0&&Outer.UV2.IsZero();
            }
            Lane.Curl(.5f,&Paid);
            Good&=Paid.Num()==1&&FMath::Abs(Paid[0].Value-.87f)<.0001f&&
                Lane.Bows.Num()==2&&Lane.Volume()==Volume&&Lane.FallingFilm.IsEmpty();
        }
        // The carried fourth row crosses the last bank surveyed at
        // launch. Follow it through an open lane, a higher receiving
        // cell and a closed next cell. Row two still holds the strip.
        for(int Bank:{0,1,2}) {
            FFlood Lane;
            Lane.Sheet=Sheet;
            Lane.Bed.Init(0.f,FFlood::Cells);
            Lane.Froth=Lane.Qx=Lane.Qy=Lane.Bed;
            Lane.H.Init(Level,FFlood::Cells);
            Lane.Aperture.Init(1.f,FFlood::Cells);
            const int Shelf=FFlood::Source+3*Sign,Next=Shelf+Sign;
            if(Bank==1) Lane.H[Shelf]=124.f;
            if(Bank==2) Lane.Aperture[Next]=0.f;
            auto Arc=Lip;
            Arc.Foot.X=-55.*Sign;
            Lane.Breakers.Add(Arc);
            const double Before=Lane.Volume();
            FFlood::FReturnAir Paid;
            const int End=Rate*7/12,FirstLook=Rate*13/24;
            Good&=Lane.CellAt(Arc.Foot+(Arc.Flow+Arc.Throw)*Arc.Life)==Shelf;
            for(int n=Rate/4+1;n<=End;++n) {
                Lane.Curl(1.f/Rate,&Paid);
                if(n!=FirstLook&&n!=End) continue;
                Lane.DrawBreakers();
                const auto* Mesh=Sheet->GetProcMeshSection(2);
                constexpr int Mid=4*Bands+Bands/2;
                if(Lane.FallingFilm.Num()!=1||!Mesh||!Mesh->bSectionVisible||
                   !Mesh->ProcVertexBuffer.IsValidIndex(Mid)) return false;
                const auto& Knot=Mesh->ProcVertexBuffer[Mid];
                const int Cell=Lane.CellAt(Knot.Position+Lane.Origin);
                if(Cell!=(n==End?Next:Shelf)) return false;
                const double Gap=Knot.Position.Z-Lane.H[Cell];
                const bool Clear=n==End||Bank!=1;
                const bool Wet=Clear&&(n!=End||Bank==0);
                UE_LOG(LogTemp,Display,TEXT("Parcel corner %d Hz sign %d bank %d end %d x %.3f gap %.3f cover %d film %.4f"),
                    Rate,Sign,Bank,int(n==End),Knot.Position.X,Gap,int(Knot.Color.A),Knot.UV2.Y);
                Good&=(Clear?Gap>1.:Gap<-.5)&&(Knot.Color.A>0)==Wet&&(Knot.UV2.Y>0.)==Wet;
            }
            Good&=Paid.Num()==1&&Lane.Bows.Num()==2&&Lane.Volume()==Before;
        }
        // A stopped tip lands on a ridge. The middle of its pulse falls
        // farther downstream, crossing that height over a lower receiver.
        // Compare a flat pool, an intervening crest and a shorter survey.
        for(int Bank:{0,1,2,3}) {
            FFlood Lane;
            Lane.Sheet=Sheet;
            Lane.Bed.Init(0.f,FFlood::Cells);
            Lane.Froth=Lane.Qx=Lane.Qy=Lane.Bed;
            constexpr float Ridge=216.13f;
            Lane.H.Init(Ridge,FFlood::Cells);
            const int Shelf=FFlood::Source+Sign,Next=Shelf+Sign;
            if(Bank!=1) Lane.H[Next]=190.79f;
            if(Bank==2) Lane.H[Shelf]=245.f;
            const double Before=Lane.Volume();
            auto Arc=Lip;
            Arc.Foot=V(-Sign*513.23,0.,267.05);
            Arc.Flow=V(Sign*620.8*.42,0.,0.);
            Arc.Throw=V(Sign*620.8*.58,0.,422.33);
            Arc.MetFeed=Arc.MetAt=.2119;
            Arc.KickZ=-106.032;
            Arc.MeanKickZ=Arc.KickZ/(Bands-1);
            Arc.SupplyLine->Braking[Bands/2]=float(Arc.KickZ);
            Arc.HalfWidth=110.11f;
            Arc.Age=.5f;
            Arc.Life=Bank==3?1.03125f:1.27916f;
            Lane.Breakers.Add(Arc);
            FFlood::FReturnAir Paid;
            const int FirstLook=Rate*9/8,End=Rate*7/6;
            for(int n=Rate/2+1;n<=End;++n) {
                Lane.Curl(1.f/Rate,&Paid);
                if(n!=FirstLook&&n!=End) continue;
                Lane.DrawBreakers();
                const auto* Mesh=Sheet->GetProcMeshSection(2);
                constexpr int Mid=4*Bands+Bands/2,Tip=8*Bands+Bands/2;
                if(Lane.FallingFilm.Num()!=1||!Mesh||!Mesh->bSectionVisible||
                   !Mesh->ProcVertexBuffer.IsValidIndex(Tip)) return false;
                const auto& Knot=Mesh->ProcVertexBuffer[Mid];
                const int Cell=Lane.CellAt(Knot.Position+Lane.Origin);
                if(Cell!=(n==End?Next:Shelf)) return false;
                const double Gap=Knot.Position.Z-Lane.H[Cell];
                const bool Clear=n==End?Bank!=1:Bank!=2;
                const bool Wet=n==End?Bank==0:Clear;
                const auto& Tail=Lane.FallingFilm[0];
                const double Plane=Arc.TipAt(Tail.ReturnedAt-Tail.FirstWet,Lane.Gravity).Z;
                UE_LOG(LogTemp,Display,TEXT("Tail land %d Hz sign %d bank %d end %d z %.3f plane %.3f gap %.3f cover %d film %.4f"),
                    Rate,Sign,Bank,int(n==End),Knot.Position.Z,Plane,Gap,int(Knot.Color.A),Knot.UV2.Y);
                Good&=Tail.FirstWet>0.f&&FMath::Abs(Plane-Ridge)<.1&&Mesh->ProcVertexBuffer[Tip].Color.A==0&&
                    (Clear?Gap>10.:Gap<-4.)&&(Knot.Color.A>0)==Wet&&(Knot.UV2.Y>0.)==Wet;
            }
            Good&=Paid.Num()==1&&Lane.Bows.Num()==2&&Lane.Volume()==Before;
        }
        // A ridge receives the middle of the measured 776 cm/s sheet.
        // On the sloping bank two adjacent parcels still fly over water.
        // Check the same rise without a low side as a submerged control.
        for(bool Lee:{false,true}) {
            FFlood Lane;
            Lane.Sheet=Sheet;
            Lane.Bed.Init(0.f,FFlood::Cells);
            Lane.Froth=Lane.Qx=Lane.Qy=Lane.Bed;
            Lane.H.Init(Level,FFlood::Cells);
            constexpr int N=FFlood::N,C=N/2;
            Lane.MeshBounds=FIntRect(C-5,C-2,C+6,C+3);
            for(int i=0;i<N;++i) Lane.MeshX.Sample[i]=Lane.MeshY.Sample[i]=i;
            for(int j=-2;j<=2;++j) for(int i=-5;i<=5;++i) {
                const int Cell=FFlood::Source+i+N*j;
                const double Lift=i*Sign>=3?42.:i*Sign==1?-Lip.FeedDepth:0.;
                const double Drop=Lee&&i*Sign>=2&&j*Sign>0?62.:0.;
                Lane.H[Cell]=float(Lip.Foot.Z+Lift-Drop);
                Lane.P.Add(Lane.AtCell(Cell)+Up*Lane.H[Cell]);
                Lane.Colors.Add(FColor::White);
            }
            const double Before=Lane.Volume();
            FFlood::FReturnAir Paid;
            Lane.Breakers.Add(Lip);
            // After full release the speed along each lane is constant
            // and its height is ballistic. Recover that velocity from
            // the published position and the original release point.
            const int First=5*Rate/12,Last=Rate/2;
            const double Shed=Lip.HalfWidth/Lip.Throw.Size();
            const double T0=double(First)/Rate-Shed,T1=double(Last)/Rate-Shed;
            const V Mid=Lip.Foot+Lip.Flow*.5+(Lip.Throw-Up*(.5*Lane.Gravity*T1))*T1;
            const double CentreGap=Mid.Z-Lane.SurfaceZ(Mid,Lane.CellAt(Mid));
            V Expected[2]{};
            bool Clear=true;
            for(int n=Rate/4+1;n<=Last;++n) {
                Lane.Curl(1.f/Rate,&Paid);
                Lane.DrawBreakers();
                if(n<First) continue;
                const auto* Mesh=Sheet->GetProcMeshSection(2);
                const bool Alive=Lane.FallingFilm.Num()==1&&Mesh&&Mesh->bSectionVisible&&
                    Mesh->ProcVertexBuffer.IsValidIndex(FilmRows*Bands-1);
                if(n==First&&(!Alive||Lane.FallingFilm[0].FirstWet<=0.f)) return false;
                for(int q=0;q<2;++q) {
                    const int x=9+q,At=4*Bands+x;
                    if(n==First) {
                        const V P=Mesh->ProcVertexBuffer[At].Position;
                        const V From=Lip.Foot+Lip.Flow*Shed+V::RightVector*(Sign*Lip.HalfWidth*(2.*x/(Bands-1)-1.));
                        Expected[q]=P+((P-From)/T0-Up*(.5*Lane.Gravity*T1))*(T1-T0);
                    }
                    if(n==Last) {
                        const V Here=Expected[q];
                        const int Cell=Lane.CellAt(Here);
                        if(Cell<0) return false;
                        const double Gap=Here.Z-Lane.SurfaceZ(Here,Cell);
                        const int Cover=Alive?Mesh->ProcVertexBuffer[At].Color.A:0;
                        UE_LOG(LogTemp,Display,TEXT("Tail flank %d Hz sign %d lee %d band %d centre %.3f gap %.3f live %d cover %d credits %d"),
                            Rate,Sign,int(Lee),x,CentreGap,Gap,int(Alive),Cover,Paid.Num());
                        Clear&=(Lee?Gap>5.:Gap<-12.)&&(Cover>0)==Lee;
                        if(Lee&&Alive) Clear&=Mesh->ProcVertexBuffer[At].Position.Equals(Here,.01)&&
                            Mesh->ProcVertexBuffer[At].UV2.Y>0.&&Mesh->ProcVertexBuffer[4*Bands+Bands/2].Color.A==0;
                    }
                    if(Lee) Clear&=Alive&&Mesh->ProcVertexBuffer[At].Color.A>0;
                }
            }
            Lane.Curl(.5f,&Paid);
            Good&=Shed>Lip.MetAt&&T1<Lip.Life&&CentreGap<-15.&&Clear&&Paid.Num()==1&&Lane.Bows.Num()==2&&
                Lane.Breakers.IsEmpty()&&Lane.FallingFilm.IsEmpty()&&Lane.Volume()==Before;
        }
        // Stop the tip at 59.7 ms. The feed is still filling at impact.
        // Row seven crosses a raised receiver with two different parcels.
        FFlood Run;
        Run.Sheet=Sheet;
        Run.H.Init(Level,FFlood::Cells);
        Run.Bed.Init(0.f,FFlood::Cells);
        Run.Froth=Run.Qx=Run.Qy=Run.Bed;
        const int BankCell=FFlood::Source+2*Sign;
        Run.H[FFlood::Source]=100.f;
        Run.H[BankCell]=118.5f;
        const double Water=Run.Volume();
        auto Pulse=Lip;
        Pulse.Foot=Up*Run.H[FFlood::Source];
        Pulse.Flow=V(Sign*600.*.42,0.,0.);
        Pulse.MetFeed=Pulse.MetAt=.0597;
        Pulse.Throw=V(Sign*600.*.58,0.,Run.Gravity*Pulse.MetAt+220.84);
        Pulse.KickZ=-220.84;
        Pulse.MeanKickZ=Pulse.KickZ/(Bands-1);
        Pulse.SupplyLine->Braking[Bands/2]=float(Pulse.KickZ);
        Pulse.HalfWidth=79.9f; Pulse.FeedDepth=39.8f;
        Pulse.Age=1.f/12.f; Pulse.Life=float(2.*Pulse.Throw.Z/Run.Gravity);
        Run.Breakers.Add(Pulse);
        FFlood::FReturnAir Returns;
        const int Last=(7*Rate+23)/24;
        for(int n=Rate/12+1;n<=Last;++n) {
            Run.Curl(1.f/Rate,&Returns);
            if(n!=Rate/4&&n!=Last) continue;
            Run.DrawBreakers();
            const auto* Mesh=Sheet->GetProcMeshSection(2);
            constexpr int Mid=7*Bands+Bands/2;
            if(Run.FallingFilm.Num()!=1||!Mesh||!Mesh->bSectionVisible||
               !Mesh->ProcVertexBuffer.IsValidIndex(Mid)) return false;
            const auto& Knot=Mesh->ProcVertexBuffer[Mid];
            const double Clock=double(n)/Rate,Shed=Clock/8.;
            // Recover release independently from horizontal travel and
            // the published texture label. Both parcels predate the hit.
            const double Travel=(600.*Clock-Sign*Knot.Position.X)/348.;
            const double Label=-Sign*Knot.UV0.X*(4.*Pulse.HalfWidth)/Pulse.Throw.Size();
            const double Entry=(1.5*FFlood::Width+348.*Shed)/600.;
            const double T=Entry-Shed;
            const double Rim=Pulse.Foot.Z+T*(Pulse.Throw.Z-.5*Run.Gravity*T)+
                Pulse.KickZ*(Entry-Pulse.MetAt)*(1.-Shed/Pulse.MetAt)-Run.H[BankCell];
            const double Gap=Knot.Position.Z-Run.H[BankCell];
            const bool Clear=n==Last;
            UE_LOG(LogTemp,Display,TEXT("Parcel feed %d Hz sign %d travel %.5f label %.5f rim %.3f gap %.3f cover %d film %.4f"),
                Rate,Sign,Travel,Label,Rim,Gap,int(Knot.Color.A),Knot.UV2.Y);
            Good&=Shed<Pulse.MetAt&&Clock*Pulse.Throw.Size()<2.*Pulse.HalfWidth&&
                FMath::Abs(Travel-Shed)<.00001&&FMath::Abs(Label-Shed)<.00001&&
                Run.CellAt(Knot.Position+Run.Origin)==BankCell&&
                (Clear?Rim>2.&&Gap>.8:Rim<-.5&&Gap<-.5)&&
                (Knot.Color.A>0)==Clear&&(Knot.UV2.Y>0.)==Clear;
        }
        Good&=Returns.Num()==1&&Run.Bows.Num()==2&&Run.Volume()==Water;
    }
    return Good;
}

void FFlood::Curl(float Dt,FReturnAir* AfterFlow)
{
    // Pad contact is solved after the last water step. These pending
    // releases have already travelled for one interval by the next
    // spray pass. Timber and drop impacts are sampled later this step.
    auto Advance=[&](FRing& Pulse) {
        Pulse.Age+=Dt;
        V Travel=Pulse.Drift*Dt;
        if(Pulse.Ejection<=0.f) {
            const int Cell=CellAt(Origin+Pulse.Point);
            if(Cell>=0&&H[Cell]>1.f) {
                const V Current=V(Qx[Cell],Qy[Cell],0.)/H[Cell];
                Pulse.Drift=FMath::Lerp(Pulse.Drift,Current,1.-FMath::Exp(-9.*Dt));
                Travel=Pulse.Drift*Dt;
            }
        } else if(!Pulse.Upstream.IsZero()||Pulse.JetSlip.IsSet()) {
            // The rising sheet keeps its launch velocity. Only the
            // fraction of this step after the apex exchanges momentum.
            const double Apex=double(Pulse.Ejection)/Gravity;
            const double Fall=FMath::Clamp(double(Pulse.Age)-Apex,0.,double(Dt));
            if(Fall>0.) {
                const double Share=1.-FMath::Exp(-Fall/Apex);
                const V Slip=Pulse.FallingSlip(*this,Dt,Fall);
                Travel+=Slip*(Fall-Apex*Share);
                Pulse.Drift+=Slip*Share;
            }
        }
        Pulse.Point+=Travel;
    };
    for(auto& Pulse:Landings) Advance(Pulse);
    for(int k=DropWaves.Num()-1;k>=0;--k) {
        auto& Wavelet=DropWaves[k];
        Advance(Wavelet);
        const int Base=CellAt(Origin+Wavelet.Point);
        if(Base<0||H[Base]<=.12f||Wavelet.Age*Wavelet.Speed>=2.f*Wavelet.Radius)
            DropWaves.RemoveAtSwap(k,1,EAllowShrinking::No);
    }
    for(int k=Rings.Num()-1;k>=0;k--) {
        Advance(Rings[k]);
        if(Rings[k].Age>1.17f) Rings.RemoveAtSwap(k);
    }
    for(int k=SurfacePrints.Num()-1;k>=0;--k) {
        auto& A=SurfacePrints[k];
        A.Age+=Dt;
        if(A.PrintShare()<=0.f) SurfacePrints.RemoveAt(k,1,EAllowShrinking::No);
    }
    for(int k=FallingFilm.Num()-1;k>=0;--k) {
        auto& A=FallingFilm[k];
        A.Age+=Dt;
        if(!AirborneTail(*this,A)) {
            KeepPrint(A);
            FallingFilm.RemoveAt(k,1,EAllowShrinking::No);
        }
    }
    AdvanceBreakers(Dt,0,AfterFlow);
}

void FFlood::KeepPrint(FBreaker& A)
{
    if(SurfacePrints.Num()<BreakerLimit&&A.PrintShare()>0.f) SurfacePrints.Add(MoveTemp(A));
}

void FFlood::EndBreaker(int k,V Tip,int i,bool Landing,float Dt,FReturnAir* AfterFlow)
{
    auto& A=Breakers[k];
    if(i>=0&&H[i]>1&&Froth.Num()==Cells&&(A.FeedDepth<=0.f||Landing)) {
        const int Carried=Landing?CrestWash(A,Tip,i,Dt):INDEX_NONE;
        const int AirCell=Carried>=0?Carried:i;
        const float Fraction=A.ReturnedAir(AirCell);
        if(Carried>=0&&AfterFlow) AfterFlow->Emplace(AirCell,Fraction);
        else Froth[AirCell]=FMath::Max(Fraction,Froth[AirCell]);
    }
    if(Landing&&Gravity*A.Age>A.Throw.Z+A.KickZ) {
        A.ReturnedAt=A.Age;
        if(AirborneTail(*this,A)) FallingFilm.Add(MoveTemp(A));
        else KeepPrint(A);
    }
    Breakers.RemoveAtSwap(k);
}

// Match the 711.5 cm/s street breaker with a flat receiver so that
// the only new bubbles come from its first impact. Reverse the run
// and close one outer lane independently of the entering sheet.
bool CheckReturningFoam()
{
    bool Good=true;
    // A pressure sheet shed at an exposed hull, with no slit or fed
    // column. Compare its two physical triangles with the level fallback.
    for(int Rate:{24,60,120}) for(int Sign:{-1,1}) for(int Mode=0;Mode<4;++Mode)
    for(bool Mesh:{false,true}) {
        FFlood Lane;
        constexpr float Old=.204320f;
        constexpr int Mid=FFlood::N/2;
        const int Seat=FFlood::Source+Sign*2;
        const int Base=FMath::Min(Seat,Seat+Sign);
        const float Step=1.f/Rate;
        // Flat contact, trough, rising face, then a drop below the
        // release level that leaves the tip aloft at nominal expiry.
        const float Inner=Mode==1?152.f:Mode==2?142.f:Mode==3?110.f:150.f;
        const float Outer=Mode==1?112.f:Mode==2?169.f:Inner;
        Lane.Origin=V(1422.,-881.,0.);
        Lane.H.Init(150.f,FFlood::Cells);
        Lane.Bed.Init(0.f,FFlood::Cells);
        Lane.Froth.Init(Old,FFlood::Cells);
        if(Mesh) {
            Lane.MeshBounds=FIntRect(0,0,2,2);
            Lane.MeshX.Sample[Base%FFlood::N+1]=1;
            Lane.MeshY.Sample[Mid+1]=1;
        }
        for(int j:{Base,Base+1,Base+FFlood::N,Base+FFlood::N+1}) {
            Lane.H[j]=j%FFlood::N==Seat%FFlood::N?Inner:Outer;
            if(Mesh) {
                Lane.P.Add(Lane.AtCell(j)-Lane.Origin+Up*Lane.H[j]);
                Lane.Colors.Add(FColor::White);
            }
        }
        constexpr double Lift=147.,Run=720.,Slip=Run-.72*Lift;
        const V Axis(Sign,0.,0.);
        Lane.Qx=Lane.H;
        for(float& Q:Lane.Qx) Q*=float(Sign*Slip);
        Lane.Qy=Lane.Bed;
        const auto PriorX=Lane.Qx;
        const double Volume=Lane.Volume();
        const double End=Mode==0?.30+.5*Step:Mode==3?.30+Step:.29;
        const V Start=Lane.Origin+V(Sign*(2.4*FFlood::Width-End*Run),.25*FFlood::Width,150.);
        Lane.BreakSurface(Start,Axis*Slip,(Axis*.72+Up)*Lift,60.f);
        if(Lane.Breakers.Num()!=1) return false;
        auto& Sheet=Lane.Breakers[0];
        Sheet.Age=float(End-Step);
        const V Prior=Sheet.TipAt(Sheet.Age,Lane.Gravity);
        const V Tip=Sheet.TipAt(Sheet.Age+Step,Lane.Gravity);
        const double PriorGap=Prior.Z-Lane.SurfaceZ(Prior-Lane.Origin,Seat);
        const double Gap=Tip.Z-Lane.SurfaceZ(Tip-Lane.Origin,Seat);
        const double Expected=Tip.Z-(Mesh?.6*Inner+.4*Outer:Inner);
        const bool Wet=Mode==0||Mode==(Mesh?2:1);
        Good&=Lane.CellAt(Start)==FFlood::Source&&Lane.CellAt(Prior)==Seat&&Lane.CellAt(Tip)==Seat&&
            Lane.SurfaceZ(Start-Lane.Origin,FFlood::Source)==150.&&Sheet.FeedDepth==0.f&&Sheet.HalfHeight==0.f&&
            FMath::Abs(Sheet.Life-.3)<.00001&&PriorGap>.1&&FMath::Abs(Gap-Expected)<.001&&(Gap<0.)==Wet;
        FFlood::FReturnAir Credits;
        Lane.Curl(Step,&Credits);
        UE_LOG(LogTemp,Display,TEXT("Free crown %d Hz sign %d mode %d mesh %d prior %.3f level %.3f surface %.3f live %d air %.6f credits %d"),
            Rate,Sign,Mode,int(Mesh),PriorGap,Tip.Z-Inner,Gap,Lane.Breakers.Num(),Lane.Froth[Seat],Credits.Num());
        // At expiry only contact can buy air. The uncontacted arc can
        // retire or continue. Neither choice should issue an impulse.
        Good&=(Mode==3||Lane.Breakers.Num()==int(!Wet))&&Credits.IsEmpty()&&Lane.Bows.IsEmpty()&&
            Lane.FallingFilm.IsEmpty()&&Lane.SurfacePrints.IsEmpty()&&Lane.Sprays.Num()==8&&
            Lane.Volume()==Volume&&Lane.Qx==PriorX&&Lane.Qy==Lane.Bed;
        for(int i=0;i<FFlood::Cells;++i) Good&=Lane.Froth[i]==(i==Seat&&Wet?.87f:Old);
    }
    // A rising hull film is still leaving the first passing face.
    // The following tick it descends through a different face. Reflect
    // both surfaces and also let a steep wave catch the rising tip.
    for(int Sign:{-1,1}) for(bool Strike:{false,true}) {
        FFlood Lane;
        constexpr float Step=1.f/24,Old=.390284f;
        constexpr double Run=491.058,Lift=178.083;
        const V Axis=V(Sign*81.47,7.83,0.).GetSafeNormal();
        const V Foot(Sign*2020.92,-230.48,105.30);
        auto Arc=[&](double T) {return Foot+Axis*(Run*T)+Up*(T*(Lift-490.*T));};
        const V Prior=Arc(3./24.),Here=Arc(4./24.),Next=Arc(5./24.);
        const int Seat=Lane.CellAt(Here);
        if(Seat<0||Seat!=Lane.CellAt(Prior)||Seat!=Lane.CellAt(Next)) return false;
        Lane.Bed.Init(0.f,FFlood::Cells);
        Lane.H.Init(float(Here.Z-7.055),FFlood::Cells);
        Lane.Froth.Init(Old,FFlood::Cells);
        Lane.Qx=Lane.Qy=Lane.Bed;
        const double Volume=Lane.Volume();
        const int Base=Seat-FFlood::N-1;
        Lane.MeshBounds=FIntRect(0,0,3,2);
        Lane.MeshX.Sample[Base%FFlood::N+1]=1;
        Lane.MeshX.Sample[Base%FFlood::N+2]=2;
        Lane.MeshY.Sample[Base/FFlood::N+1]=1;
        Lane.Colors.Init(FColor::White,6);
        auto Face=[&](V A,V B,double From,double To) {
            Lane.P.Reset();
            for(int j:{0,1,2,FFlood::N,FFlood::N+1,FFlood::N+2}) {
                V P=Lane.AtCell(Base+j);
                P.Z=FMath::Lerp(A.Z-From,B.Z-To,((P-A)|Axis)/((B-A)|Axis));
                Lane.P.Add(P);
            }
            return FMath::Abs(A.Z-Lane.SurfaceZ(A,Seat)-From)<.001&&FMath::Abs(B.Z-Lane.SurfaceZ(B,Seat)-To)<.001;
        };
        Lane.BreakSurface(Foot,Axis*(Run-.72*Lift),(Axis*.72+Up)*Lift,59.233f);
        if(Lane.Breakers.Num()!=1) return false;
        Lane.Breakers[0].Age=3.f*Step;
        const double Gap=Strike?4.6789:-4.6789;
        Good&=Face(Prior,Here,Gap,-.2972)&&Here.Z>Prior.Z&&Next.Z<Here.Z;
        FFlood::FReturnAir Credits;
        Lane.Curl(Step,&Credits);
        const float First=Lane.Froth[Seat];
        const int Live=Lane.Breakers.Num();
        Good&=Live==int(!Strike)&&First==(Strike?.87f:Old);
        Good&=Face(Here,Next,4.5707,-.4390);
        Lane.Curl(Step,&Credits);
        UE_LOG(LogTemp,Display,TEXT("Rising crown %d strike %d prior %.4f live %d air %.6f next %.6f"),
            Sign,int(Strike),Gap,Live,First,Lane.Froth[Seat]);
        Good&=Lane.Breakers.IsEmpty()&&Credits.IsEmpty()&&Lane.Bows.IsEmpty()&&Lane.FallingFilm.IsEmpty()&&
            Lane.SurfacePrints.IsEmpty()&&Lane.Sprays.Num()==8&&Lane.Volume()==Volume&&Lane.Qx==Lane.Bed&&Lane.Qy==Lane.Bed;
        for(int i=0;i<FFlood::Cells;++i) Good&=Lane.Froth[i]==(i==Seat?.87f:Old);
    }
    // The first step enters the finite pool from outside. No previous
    // height is available to veto real contact on the outer wet cell.
    for(int Sign:{-1,1}) {
        FFlood Lane;
        constexpr float Dt=1.f/24;
        constexpr double Run=491.058,Lift=45.;
        const int Seat=FFlood::Source+Sign*(FFlood::N/2);
        const V Out(Sign,0.,0.);
        const double Half=FFlood::WaterCellArea(Seat)/(2.*FFlood::Width);
        const V Foot=Lane.AtCell(Seat)+Out*(Half+.5*Run*Dt)+Up*105.;
        const V Tip=Foot-Out*(Run*Dt)+Up*(Dt*(Lift-490.*Dt));
        Lane.H.Init(106.5f,FFlood::Cells);
        Lane.Bed.Init(0.f,FFlood::Cells);
        Lane.Froth=Lane.Qx=Lane.Qy=Lane.Bed;
        const double Volume=Lane.Volume();
        Lane.BreakSurface(Foot,-Out*(Run-.72*Lift),(Up-Out*.72)*Lift,59.233f);
        Good&=Lane.CellAt(Foot)==INDEX_NONE&&Lane.CellAt(Tip)==Seat&&Lift>Lane.Gravity*Dt&&Tip.Z<Lane.SurfaceZ(Tip,Seat);
        Lane.Curl(Dt);
        const double Expected=.87*UE_DOUBLE_PI*59.233*59.233/FFlood::WaterCellArea(Seat);
        UE_LOG(LogTemp,Display,TEXT("Rising crown %d from outside air %.6f expected %.6f"),Sign,Lane.Froth[Seat],Expected);
        Good&=Lane.Breakers.IsEmpty()&&FMath::Abs(Lane.Froth[Seat]-Expected)<.00001&&Lane.Volume()==Volume&&Lane.Bows.IsEmpty();
    }
    // One air cell over the measured background rides a uniform return.
    // Its translated square can intersect at most four cells, so at
    // least one must retain a quarter of its signal after drainage.
    // A broad Gaussian on the same lane must not sharpen into steps.
    for(int Rate:{24,60,120}) for(int Sign:{-1,1}) for(bool Broad:{false,true}) {
        FFlood Pool;
        constexpr float Depth=146.f,Floor=.17f,Top=.87f;
        const float Step=1.f/Rate;
        Pool.H.Init(Depth,FFlood::Cells);
        Pool.Bed.Init(0.f,FFlood::Cells);
        Pool.Qx.Init(800.f*Sign*Depth,FFlood::Cells);
        Pool.Qy.Init(-170.f*Sign*Depth,FFlood::Cells);
        Pool.Froth.Init(Floor,FFlood::Cells);
        const auto PriorX=Pool.Qx,PriorY=Pool.Qy;
        const double Water=Pool.Volume();
        double Dose=0.,Power=0.;
        for(int y=-12;y<=12;++y) for(int x=-12;x<=12;++x) {
            const int i=FFlood::Source+x+y*FFlood::N;
            const double Height=Broad?FMath::Exp(-.125*(x*x+y*y)):double(x==0&&y==0);
            Pool.Froth[i]+=float((Top-Floor)*Height);
            Dose+=Height;Power+=Height*Height;
        }
        for(int k=0;k<Rate/3;++k) Pool.AdvectFoam(Step);
        const double Keep=FMath::Exp(-1.76/3.);
        double Held=0.,Peak=0.,Contrast=0.;
        V Centre=V::ZeroVector;
        for(int y=-14;y<=14;++y) for(int x=-14;x<=14;++x) {
            const float Fraction=Pool.Froth[FFlood::Source+x+y*FFlood::N];
            const double Signal=(Fraction/Keep-Floor)/(Top-Floor);
            Good&=Signal>=-.00001&&Signal<=1.00001;
            Peak=FMath::Max(Peak,Signal);
            Held+=Signal; Contrast+=Signal*Signal;
            Centre+=V(x,y,0.)*(FFlood::Width*Signal);
        }
        const double Miss=(Centre/FMath::Max(Held,.001)-V(800.,-170.,0.)*(Sign/3.)).Size();
        UE_LOG(LogTemp,Display,TEXT("Film pulse %d Hz sign %d broad %d peak %.5f power %.5f dose %.6f error %.2f cm"),
            Rate,Sign,int(Broad),Peak,Contrast/Power,Held/Dose,Miss);
        Good&=FMath::Abs(Held/Dose-1.)<.0005&&Miss<.25*FFlood::Width&&
            (Broad?FMath::Abs(Contrast/Power-1.)<.05:Peak>=.25)&&
            Pool.Volume()==Water&&Pool.Qx==PriorX&&Pool.Qy==PriorY;
    }
    // An isolated surface patch crosses one open face. Neither column
    // has shear across the stream, a vertical drop or a fresh breaker.
    // The donor's loss must match the receiver's gain before decay.
    for(int Rate:{24,60,120}) for(int Lane:{1,-1,FFlood::N,-FFlood::N}) for(int Mode:{0,1,2}) {
        FFlood Pool;
        const int Base=FFlood::Source,Sign=Lane>0?1:-1;
        const bool AlongX=FMath::Abs(Lane)==1;
        constexpr float Depth=146.f,Air=.62f;
        const float Step=1.f/Rate;
        Pool.H.Init(Depth,FFlood::Cells);
        Pool.Bed.Init(0.f,FFlood::Cells);
        Pool.Froth=Pool.Qx=Pool.Qy=Pool.Bed;
        auto& Flux=AlongX?Pool.Qx:Pool.Qy;
        for(int i=0;i<FFlood::Cells;++i) {
            const int Offset=(AlongX?i%FFlood::N:i/FFlood::N)-FFlood::N/2;
            const bool Slow=Mode==1?Sign*Offset>0:Mode==2&&Sign*Offset<=0;
            Flux[i]=Sign*Depth*(Slow?175.f:700.f);
        }
        Pool.Froth[Base]=Air;
        const auto Prior=Flux;
        Pool.AdvectFoam(Step);
        const double Seat=Pool.Froth[Base],Ahead=Pool.Froth[Base+Lane];
        const double Budget=Air*FMath::Exp(-1.76*Step);
        double Total=0.;
        for(float Amount:Pool.Froth) Total+=Amount;
        UE_LOG(LogTemp,Display,TEXT("Film brake %d Hz lane %d mode %d seat %.6f gain %.6f total %.6f of %.6f"),
            Rate,Lane,Mode,Seat,Ahead,Total,Budget);
        Good&=Seat>0.&&Ahead>0.&&FMath::Abs(Total-Seat-Ahead)<1.e-6&&
            FMath::Abs(Total-Budget)<1.e-6&&Flux==Prior&&(AlongX?Pool.Qy:Pool.Qx)==Pool.Bed;
    }
    for(int Rate:{24,60,120}) for(int Sign:{-1,1}) for(int Mode:{0,1,2}) {
        FFlood Pool;
        const V Axis=V::ForwardVector*Sign;
        constexpr double Run=711.5,TimeToWater=.612,StartZ=108.72;
        const double Lift=FMath::Sqrt(2.*Pool.Gravity*39.18);
        const float StageZ=float(StartZ+(Lift-.5*Pool.Gravity*TimeToWater)*TimeToWater);
        const float Drift=Mode==1?float(Run*.42):781.f;
        const float Step=1.f/Rate;
        Pool.H.Init(StageZ,FFlood::Cells);
        Pool.Bed.Init(0.f,FFlood::Cells);
        Pool.Froth=Pool.Qy=Pool.Bed;
        Pool.Qx.Init(Drift*Sign*StageZ,FFlood::Cells);
        const int Base=FFlood::Source+19*Sign;
        if(Mode==2) {
            Pool.Aperture.Init(1.f,FFlood::Cells);
            for(int j=-12;j<=12;++j) Pool.Aperture[Base+FFlood::N+j]=0.f;
        }
        const auto Prior=Pool.Qx;
        const double Water=Pool.Volume();
        auto& Lip=Pool.Breakers.AddDefaulted_GetRef();
        Lip.Foot=Axis*1274.+Up*StartZ;
        Lip.Flow=Axis*(Run*.42);
        Lip.Throw=Axis*(Run*.58)+Up*Lift;
        Lip.HalfWidth=79.54f;
        Lip.FeedDepth=6.11f;
        Lip.Age=float(TimeToWater-.5*Step);
        Lip.Life=.8f;
        Pool.Curl(Step);
        const int Pulses=Pool.Landings.Num();
        const bool Single=Pool.Bows.Num()==2&&Pool.FallingFilm.Num()==1&&
            FMath::Abs(Pool.Froth[Base]-.87f)<.0001f;
        for(int j=0;j<Rate/4;++j) {
            Pool.Curl(Step);
            Pool.AdvectFoam(Step);
        }
        double Total=0.,Ahead=0.,Near=0.,Far=0.;
        for(int y=-2;y<=2;++y) for(int x=-4;x<=8;++x) {
            const float Fraction=Pool.Froth[Base+y*FFlood::N+x*Sign];
            Total+=Fraction;
            if(x>0) Ahead+=Fraction;
            if(y<0) Near+=Fraction;
            if(y>0) Far+=Fraction;
        }
        const double Budget=.87*FMath::Exp(-1.76*.25);
        UE_LOG(LogTemp,Display,TEXT("Returning film %d Hz sign %d mode %d sides %.5f %.5f ahead %.5f total %.6f of %.6f"),
            Rate,Sign,Mode,Near,Far,Ahead,Total,Budget);
        Good&=Single&&FMath::Abs(Total-Budget)<.0001&&Ahead>0.&&
            (Mode==1?Near<.0001:Near>.01)&&(Mode==0?Far>.01:Far<.0001)&&
            Pool.Volume()==Water&&Pool.Qx==Prior&&Pool.Qy==Pool.Bed&&Pool.Bows.Num()==2&&Pool.Landings.Num()==Pulses;
    }
    // The opening breach accelerates from 234 to 575 cm/s across two
    // columns. Only water crossing out of the donor can carry its air.
    for(int Rate:{24,60,120}) for(int Lane:{1,-1,FFlood::N,-FFlood::N}) {
        FFlood Pool;
        constexpr float Depth=146.f,Air=.62f;
        const float Step=1.f/Rate;
        const int Base=FFlood::Source,Sign=Lane>0?1:-1;
        Pool.H.Init(Depth,FFlood::Cells);
        Pool.Bed.Init(0.f,FFlood::Cells);
        Pool.Qx=Pool.Qy=Pool.Bed;
        auto& Flux=FMath::Abs(Lane)==1?Pool.Qx:Pool.Qy;
        auto Cross=[&](float Here,float Beyond) {
            Pool.Froth=Pool.Bed;
            Pool.Froth[Base]=Air;
            Flux[Base]=Depth*Sign*Here;
            Flux[Base+Lane]=Depth*Sign*Beyond;
            Pool.AdvectFoam(Step);
            const double Budget=Air*FMath::Exp(-1.76*Step);
            const double Sent=Pool.Froth[Base+Lane];
            Good&=FMath::Abs(Sent+Pool.Froth[Base]-Budget)<1.e-6;
            return Sent*FFlood::Width/(Budget*Step);
        };
        const double Still=Cross(0.f,575.f),Running=Cross(234.f,575.f);
        const double Facing=Cross(234.f,-234.f),Stopping=Cross(234.f,0.f);
        UE_LOG(LogTemp,Display,TEXT("Film donor %d Hz lane %d still %.4f moving %.4f facing %.4f stopped %.4f"),
            Rate,Lane,Still,Running,Facing,Stopping);
        Good&=Still==0.&&Facing==0.&&FMath::Abs(Running-234.)<.001&&FMath::Abs(Stopping-234.)<.001;
    }
    // A body displaced 6% of the wet column under a falling tail.
    // Isolate each restriction from the existing transport and decay.
    for(int Rate:{24,60,120}) for(int Sign:{-1,1}) for(int Mode:{0,1,2,3,4,5}) {
        FFlood Pool;
        const float Step=1.f/Rate;
        const int Base=FFlood::Source+Sign*(Mode==5?5:16),Next=Base+Sign,Wing=Base+FFlood::N;
        Pool.H.Init(100.f,FFlood::Cells);
        Pool.Bed.Init(0.f,FFlood::Cells);
        Pool.Froth=Pool.Qy=Pool.Bed;
        Pool.Qx.Init(80416.f*Sign,FFlood::Cells);
        Pool.Froth[Base]=.87f;
        Pool.Aperture.Init(1.f,FFlood::Cells);
        if(Mode==1||Mode==5) Pool.Aperture[Base]=.93984f;
        if(Mode==2) Pool.Aperture[Next]=.99566f;
        if(Mode==3) Pool.Aperture[Wing]=.96441f;
        if(Mode==4) Pool.Aperture[Next]=0.f;
        FFlood Control=Pool;
        Control.AdvectFoam(Step);
        FFlood::FBreaker Tail{};
        Tail.ReturnedAt=.58333f;Tail.Age=Tail.ReturnedAt+Step;Tail.FallDt=Step;Tail.StartGap=4.54;
        Tail.HalfWidth=79.54f;Tail.FeedDepth=6.11f;
        Tail.Flow=V(Sign*288.218,0.,0.);
        Tail.Throw=V(Sign*398.015,0.,280.91);
        Tail.Foot=Pool.AtCell(Base)+Up*95.-(Tail.Flow+Tail.Throw-Up*(.5*Pool.Gravity*Tail.ReturnedAt))*Tail.ReturnedAt;
        Pool.FallingFilm.Add(Tail);
        Pool.AdvectFoam(Step);
        const double Open=Mode==5?0.:FMath::Min(Pool.Aperture[Base],Pool.Aperture[Next]);
        const double Expected=Open*.87*(804.16-288.218)*Step/FFlood::Width;
        const double Flank=Expected*(Tail.HalfWidth-.5*FFlood::Width)/(2.*Tail.HalfWidth)*Pool.Aperture[Wing];
        const double Held=Control.Froth[Next]-Pool.Froth[Next];
        double Balance=0.;
        for(int i=0;i<FFlood::Cells;++i) Balance+=double(Pool.Froth[i])-Control.Froth[i];
        UE_LOG(LogTemp,Display,TEXT("Film opening %d Hz sign %d mode %d held %.6f of %.6f flank %.6f of %.6f balance %.8f"),
            Rate,Sign,Mode,Held,Expected,Pool.Froth[Wing],Flank,Balance);
        Good&=FMath::Abs(Held-Expected)<1.e-6&&FMath::Abs(Pool.Froth[Wing]-Flank)<1.e-6&&
            FMath::Abs(Balance)<1.e-6&&Pool.H==Control.H&&Pool.Qx==Control.Qx&&Pool.Qy==Control.Qy&&
            (Expected>0.?Pool.Froth[Base]>Control.Froth[Base]:Pool.Froth==Control.Froth);
    }
    // A neighbouring patch can have foam despite receiving no air
    // from this crest. Check a stopped lane and a transverse wash,
    // then share an actual gain between two tails on the graded grid.
    for(int Sign:{-1,1}) for(int Mode:{0,1,2}) {
        FFlood Pool;
        Pool.H.Init(100.f,FFlood::Cells);
        Pool.Bed.Init(0.f,FFlood::Cells);
        Pool.Froth=Pool.Bed;
        Pool.Qx.Init(78100.f*Sign,FFlood::Cells);
        Pool.Qy.Init(Mode==1?92000.f:0.f,FFlood::Cells);
        const int Base=FFlood::Source+Sign*(Mode==2?33:19),Downstream=Base+Sign;
        Pool.Froth[Base]=.87f;
        Pool.Froth[Downstream]=Mode==2?.18f:.55f;
        if(!Mode) Pool.Qx[Downstream]=0.f;
        if(Mode==2) {
            Pool.Froth[Base-FFlood::N]=1.f;
            Pool.Froth[Base+FFlood::N]=.98f;
        }
        constexpr float Step=1.f/24;
        FFlood Control=Pool;
        Control.AdvectFoam(Step);
        FFlood::FBreaker Tail{};
        Tail.Age=.5f+Step;Tail.ReturnedAt=.5f;Tail.FallDt=Step;Tail.StartGap=2.;
        Tail.HalfWidth=79.54f;Tail.FeedDepth=6.11f;
        Tail.Flow=V(Sign*299.,0.,0.);
        Tail.Throw=V(Sign*412.,0.,277.);
        Tail.Foot=Pool.AtCell(Base)+Up*95.-(Tail.Flow+Tail.Throw-Up*(.25*Pool.Gravity))*.5;
        Pool.FallingFilm.Add(Tail);
        if(Mode==2) Pool.FallingFilm.Add(Tail);
        Pool.AdvectFoam(Step);
        double Delta=0.;
        bool Bounded=true;
        for(int i=0;i<FFlood::Cells;++i) {
            Delta+=(double(Pool.Froth[i])-Control.Froth[i])*FFlood::WaterCellArea(i);
            Bounded&=Pool.Froth[i]>=0.f&&Pool.Froth[i]<=1.f;
        }
        const float Protected=Mode==2?float(.18*FMath::Exp(-1.76*Step)):Control.Froth[Downstream];
        UE_LOG(LogTemp,Display,TEXT("Return bank %d mode %d receiver %.6f -> %.6f prior %.6f area change %.6f"),
            Sign,Mode,Control.Froth[Downstream],Pool.Froth[Downstream],Protected,Delta);
        Good&=Bounded&&FMath::Abs(Delta)<.01&&Pool.Froth[Downstream]>=Protected-1.e-6f&&
            (Mode==2?Pool.Froth[Base]>Control.Froth[Base]:Pool.Froth==Control.Froth);
    }
    return Good;
}

// Recheck only the last descending endpoint. Redrawing the pool can
// change this endpoint, never the gap at the start of the interval.
int FFlood::CoveredTip(FBreaker& A,V& Tip) const
{
    if(A.FallDt<=0.f||A.StartGap<0.) return INDEX_NONE;
    Tip=A.TipAt(A.Age,Gravity);
    const int i=CellAt(Tip);
    if(RunoutFraction(i)<=0.f) return INDEX_NONE;
    if(A.PendingDepth<0.f) A.PendingDepth=float(FMath::Max(0.,SurfaceZ(Tip-Origin,i)-Tip.Z));
    return A.PendingDepth>0.f?i:INDEX_NONE;
}

void FFlood::CatchCrests()
{
    for(int k=Breakers.Num()-1;k>=0;--k) {
        V Tip;
        const int i=CoveredTip(Breakers[k],Tip);
        if(i>=0) EndBreaker(k,Tip,i,true,Breakers[k].FallDt,nullptr);
    }
}

namespace {
constexpr int FilmBands=FFlood::FBreaker::Bands;
constexpr double FilmSpread=.62;

// Preserve the integrated head when tapering towards the free edges.
// Drawing and airborne contact must use the same release velocity.
struct FFilmBend {
    double Ridges[FilmBands],Returned=0.;
    FFilmBend(double Phase,const double* BandFeed,const double* Rib,double Progress) {
        for(int x=0;x<FilmBands;x++) {
            const double S=2.*x/(FilmBands-1)-1.;
            Ridges[x]=FMath::Sin(11.*S+Phase+BandFeed[x]*(1.-Progress)*7.)+Rib[x];
            Returned+=(1.-S*S)*Ridges[x];
        }
        constexpr double MeanSquare=double(FilmBands+1)/(3.*(FilmBands-1));
        Returned/=FilmBands*MeanSquare;
    }
    double EndSpan(int x) const { return (1.+FilmSpread)*(1.+.037*Ridges[x]); }
    double Fraction(int x,double S,const FFlood::FBreaker& Face) const {
        const double Shear=Face.BankShear;
        double Head=1.-S*S*(.74-.11*(Ridges[x]+Returned));
        if(Shear!=0.) {
            // Trade head only between matching lanes. Neither may pass
            // the centreline speed, reverse or change the sum.
            const double Opposite=1.-S*S*(.74-.11*(Ridges[FilmBands-1-x]+Returned));
            const double Share=S*Shear;
            const double Room=Share>0.?FMath::Min(1.-Head,Opposite):FMath::Min(1.-Opposite,Head);
            Head+=Share*FMath::Max(.0,Room);
        }
        return FMath::Max(Head,double(Face.SharedHead));
    }
    V Flight(const FFlood::FBreaker& A,const V& Side,int x,double Time,double Fraction,
             double RiseScale,double Fall) const {
        const double S=2.*x/(FilmBands-1)-1.;
        // The inlet sets the initial width. The lateral flight stays
        // inside the 1.72 half-width checked by ClearCrestRun.
        const double Span=A.HalfWidth*S*FMath::Lerp(1.,EndSpan(x),FMath::Min(1.,Time/A.Life));
        V D=Side*Span+A.Throw*(Time*FMath::Sqrt(Fraction));
        D.Z=D.Z*RiseScale-Fall;
        return D;
    }
};

// The tip already paid for the impact. Retain the same strip only
// while a detached parcel still clears its own receiver.
bool AirborneFlank(const FFlood& Pool,const FFlood::FBreaker& A,const V& Base,double Speed,double Feed)
{
    if(A.Age-Feed>=A.Life) return false;
    const V Side=Up^Flat(A.Throw).GetSafeNormal(1.e-6,V::ForwardVector);
    double BandFeed[FilmBands],Rib[FilmBands];
    for(int x=0;x<FilmBands;++x) {
        BandFeed[x]=Feed;
        Rib[x]=.6*FMath::Cos(9.*(2.*x/(FilmBands-1)-1.)+A.Phase);
    }
    for(int y=FilmRows-1;y>=2;--y) {
        const double U=double(y)/(FilmRows-1),Shed=Feed*(1.-U),Time=A.Age-Shed;
        if(Time<FilmFree*A.Age) break;
        if(Time>=A.Life) continue;
        const double Rise=A.SourceLift(Shed,Speed);
        const FFilmBend Bend(A.Phase,BandFeed,Rib,U);
        for(int x=1;x<FilmBands-1;++x) {
            if(x==FilmBands/2) continue;
            // DrawBreakers independently masks any strand already seen entering.
            const double S=2.*x/(FilmBands-1)-1.,Flank=FMath::SmoothStep(0.,1.,FMath::Abs(S));
            const auto& Edge=A.Inlet[S>0.?1:0];
            const double Lower=Flank*Edge.Drop-(1.-Flank)*Rise;
            const double Scale=FMath::Sqrt(FMath::Lerp(1.,double(Edge.Head),Flank));
            V D=Bend.Flight(A,Side,x,Time,Bend.Fraction(x,S,A),Scale,.5*Pool.Gravity*Time*Time+Lower);
            D.Z+=A.MeetRise(A.Age,Shed,x);
            if(ParcelReturned(A,Pool.Gravity,Time,D.Z,x)) continue;
            const V Parcel=Base+D;
            const int Cell=Pool.CellAt(Parcel);
            if(Pool.RunoutFraction(Cell)>0.f&&Parcel.Z>Pool.SurfaceZ(Parcel-Pool.Origin,Cell)) return true;
        }
    }
    return false;
}

// The tip can be either the rising or the descending parcel. Follow
// only its lane through the detached rows. Both streams see the same
// gravity, so a released knot moves linearly relative to the tip.
struct FFilmCrossing {
    double At=DBL_MAX,Cover=0.;
    void Sweep(const FFlood& Pool,const FFlood::FBreaker& Tip,const FFlood::FBreaker& Face,double Dt) {
        if(Tip.Age>=Tip.Life||Face.Age>=Face.Life) return;
        const double G=Pool.Gravity,Run=Face.Throw.Size2D();
        const V From=Tip.TipAt(Tip.Age,G)-Face.Foot-Face.Flow*Face.Age;
        const V Slip=Tip.Flow+Tip.Throw-Face.Flow-Up*(G*Tip.Age);
        const V To=From+Slip*Dt,Axis=Dir(Face.Throw),Side=Up^Axis;
        const double X=From|Axis,Y=To|Axis;
        if(Run<=0.||FMath::Max(X,Y)<0.||FMath::Min(X-Run*Face.Age,Y-Run*(Face.Age+Dt))>0.) return;
        // Bound the candidate lanes by the same fan as ClearCrestRun.
        const double Begin=(From|Side)/Face.HalfWidth,End=(To|Side)/Face.HalfWidth;
        const double Left=FMath::Min(Begin,End),Right=FMath::Max(Begin,End);
        if(Left>FilmSpan||Right<-FilmSpan) return;
        constexpr double Half=.5*(FilmBands-1);
        const int First=FMath::Max(0,FMath::CeilToInt(Half*(1.+FMath::Min(Left,Left/FilmSpan)))-1);
        const int Last=FMath::Min(FilmBands-1,FMath::FloorToInt(Half*(1.+FMath::Max(Right,Right/FilmSpan)))+1);
        struct FParcel { V D,Rate; double Lane,Shed; V AtTime(double T) const { return D+Rate*T; } };
        const bool Descending=Slip.Z<0.;
        auto Cross=[&](const FParcel& A,const FParcel& B,const FParcel& C) {
            auto Gap=[&](double T) {
                const V P=A.AtTime(T);
                const double Oriented=P|((B.AtTime(T)-P)^(C.AtTime(T)-P));
                return Descending?Oriented:-Oriented;
            };
            double L=0.,R=Dt,High=Gap(L),Low=Gap(R);
            if(High<0.||Low>=0.) return;
            // Intersect the moving plane first, then verify the finite
            // face. Reject a near-parallel or unresolved intersection.
            double T=0.;
            for(int Pass=0;Pass<4&&High>0.;++Pass) {
                T=L+(R-L)*High/(High-Low);
                const double D=Gap(T);
                if(D>0.) { L=T; High=D; }
                else { R=T; Low=D; }
            }
            if(T>=At||Tip.Age+T>=Tip.Life||Face.Age+T>=Face.Life) return;
            const V P=A.AtTime(T),Q=B.AtTime(T),W=C.AtTime(T);
            const double a=(Q^W).Z,b=(W^P).Z,c=(P^Q).Z,Sum=a+b+c;
            if(Sum>=-UE_SMALL_NUMBER||FMath::Max3(a,b,c)>0.||
               FMath::Abs((a*P.Z+b*Q.Z+c*W.Z)/Sum)>UE_KINDA_SMALL_NUMBER) return;
            const double TipZ=Slip.Z-G*T;
            const double FaceZ=TipZ+(a*A.Rate.Z+b*B.Rate.Z+c*C.Rate.Z)/Sum;
            if(FaceZ*TipZ>=0.) return;
            // The descending front can pay only as far as its apex parcel.
            if(!Descending&&G*(Face.Age+T-(a*A.Shed+b*B.Shed+c*C.Shed)/Sum)<=Face.Throw.Z) return;
            const V Point=Tip.TipAt(Tip.Age+T,G);
            const int Cell=Pool.CellAt(Point);
            if(Pool.RunoutFraction(Cell)<1.f||Point.Z<=Pool.SurfaceZ(Point-Pool.Origin,Cell)) return;
            const double S=(a*A.Lane+b*B.Lane+c*C.Lane)/Sum;
            if(FMath::Abs(S)>=1.) return;
            At=T;
            Cover=1.-S*S;
        };
        const double Speed=Face.Throw.Size(),Feed=Face.Pulse(Speed);
        double Rib[FilmBands],BandFeed[FilmBands];
        for(int x=0;x<FilmBands;++x) {
            Rib[x]=.6*FMath::Cos(9.*(x/Half-1.)+Face.Phase);
            BandFeed[x]=Feed;
        }
        FParcel Strips[2][FilmBands];
        for(int y=FilmRows-1;y>=0;--y) {
            const double U=double(y)/(FilmRows-1),Shed=Feed*(1.-U),Time=Face.Age-Shed;
            if(Time<FilmFree*Face.Age) break;
            const double Rise=Face.SourceLift(Shed,Speed);
            const FFilmBend Bend(Face.Phase,BandFeed,Rib,U);
            auto* Row=Strips[y%2];
            for(int x=First;x<=Last;++x) {
                const double S=x/Half-1.,Flank=FMath::SmoothStep(0.,1.,FMath::Abs(S));
                const auto& Bank=Face.Inlet[S>0.?1:0];
                const double Lower=Flank*Bank.Drop-(1.-Flank)*Rise;
                const V Offset=Side*(Face.HalfWidth*S);
                V Launch=Face.Throw*FMath::Sqrt(Bend.Fraction(x,S,Face))+
                    Offset*((Bend.EndSpan(x)-1.)/Face.Life);
                Launch.Z*=FMath::Sqrt(FMath::Lerp(1.,double(Bank.Head),Flank));
                Row[x]={Offset+Launch*Time-Up*(.5*G*Time*Time+Lower)-From,
                    Launch-Up*(G*Time)-Slip,S,Shed};
            }
            if(y==FilmRows-1) continue;
            const auto* Next=Strips[(y+1)%2];
            for(int x=First;x<Last;++x) {
                Cross(Row[x],Row[x+1],Next[x]);
                Cross(Row[x+1],Next[x+1],Next[x]);
            }
        }
    }
};
}

// Preserve the shape of the leading row when its centre enters the
// receiver. Record the lateral station and its lag in the run frame.
// The vertical kick changes entry time but never the forward velocity.
void FFlood::FBreaker::EntryRim(double At,FVector2D (&Rim)[Bands]) const
{
    double Rib[Bands],Feed[Bands]{};
    for(int x=0;x<Bands;++x)
        Rib[x]=.6*FMath::Cos(9.*(2.*x/(Bands-1)-1.)+Phase);
    const FFilmBend Bend(Phase,Feed,Rib,1.);
    const V Run=Dir(Throw),Side=Up^Run;
    for(int x=0;x<Bands;++x) {
        const double S=2.*x/(Bands-1)-1.;
        const V Offset=Bend.Flight(*this,Side,x,At,Bend.Fraction(x,S,*this),1.,0.)-Throw*At;
        Rim[x]=FVector2D(Offset|Side,Offset|Run);
    }
}

static void MeetCrests(FFlood& Pool,double Dt)
{
    using FLip=FFlood::FBreaker;
    struct FFront {
        FLip* Lip;
        FFront* Peer=nullptr;
        double At=DBL_MAX,Cover=0.;
        void Offer(FFront* Other,const FFilmCrossing& Contact) {
            if(Contact.At<At) { At=Contact.At; Cover=Contact.Cover; Peer=Other; }
            else if(Contact.At==At) Peer=nullptr; // no pair for a simultaneous three-way meeting
        }
    };
    TArray<FFront,TInlineAllocator<FFlood::BreakerLimit>> Rising,Falling;
    const double G=Pool.Gravity;
    if(G<=0.) return;
    for(auto& A:Pool.Breakers) {
        if(!A.SupplyLine||A.MetAt>0.||A.HalfHeight>0.f||A.Age<=0.f||A.FeedDepth<=0.f||A.HalfWidth<=0.f||A.Throw.IsNearlyZero()) continue;
        if(A.Throw.Z>G*(A.Age+Dt)) Rising.Add({&A});
        else if(A.Throw.Z<G*A.Age) Falling.Add({&A});
    }
    if(Rising.IsEmpty()||Falling.IsEmpty()) return;
    for(auto& Down:Falling) {
        const auto& A=*Down.Lip;
        for(auto& Upward:Rising) {
            FFilmCrossing Contact;
            Contact.Sweep(Pool,A,*Upward.Lip,Dt);
            Contact.Sweep(Pool,*Upward.Lip,A,Dt);
            if(Contact.At>Dt) continue;
            Down.Offer(&Upward,Contact);
            Upward.Offer(&Down,Contact);
        }
    }
    // Each front has one velocity. Take only reciprocal first contacts.
    // The triangular response integrates to half the emitted volume.
    // Stop at the apex parcel so no upward jet gains upward speed.
    for(const auto& Down:Falling) {
        if(!Down.Peer||Down.Peer->Peer!=&Down) continue;
        auto& A=*Down.Lip;
        auto& B=*Down.Peer->Lip;
        const double Ta=A.Age+Down.At,Tb=B.Age+Down.At;
        const double Fall=G*Ta-A.Throw.Z,Rise=B.Throw.Z-G*Tb;
        const double Sa=A.Throw.Size(),Sb=B.Throw.Size();
        const double Fa=FMath::Min(Fall/G,2.*A.HalfWidth/Sa);
        const double Fb=FMath::Min(Tb,2.*B.HalfWidth/Sb);
        const double Ma=A.HalfWidth*A.Column()*Fa*Sa,Mb=B.HalfWidth*B.Column()*Fb*Sb;
        const double J=FMath::Min3(Down.Cover*(Fall+Rise)*Ma*Mb/(Ma+Mb),Fall*Ma,Rise*Mb);
        // Only the water still rising at impact can brake the falling
        // strip. The tip is fastest. Some flanks have already turned.
        double Rib[FilmBands],Feed[FilmBands]{},Active[FilmBands];
        for(int x=0;x<FilmBands;++x)
            Rib[x]=.6*FMath::Cos(9.*(2.*x/(FilmBands-1)-1.)+B.Phase);
        const FFilmBend Bend(B.Phase,Feed,Rib,1.);
        double Wet[2]{},Moving[2]{};
        for(int x=0;x<FilmBands;++x) {
            const double S=2.*x/(FilmBands-1)-1.;
            const double Flank=FMath::SmoothStep(.0,1.,FMath::Abs(S));
            const int Edge=S>0.?1:0;
            const double Head[]={1.-Flank*(1.-A.Inlet[Edge].Head),1.-Flank*(1.-B.Inlet[Edge].Head)};
            const double Speed=B.Throw.Z*FMath::Sqrt(FMath::Max(.0,Head[1]*Bend.Fraction(x,S,B)));
            Active[x]=FMath::Clamp((Speed-G*Tb)/Rise,0.,1.);
            for(int k:{0,1}) {
                const double Area=Head[k]*((x==0||x==FilmBands-1)?.5:1.);
                Wet[k]+=Area;
                Moving[k]+=Area*Active[x];
            }
        }
        // Integrate the same inlet as Column(). Match both impulses
        // by taking the lesser loaded fraction. Unload the flanks first.
        const double Share=FMath::Min(Moving[0]/Wet[0],Moving[1]/Wet[1]);
        auto Transfer=[&](FLip& Lip,int k,double Change) {
            const double Amount=Share*Wet[k];
            const double Side=Moving[k]>1.?FMath::Clamp((Amount-1.)/(Moving[k]-1.),0.,1.):0.;
            Lip.KickZ=Change*FMath::Min(1.,Amount);
            Lip.MeanKickZ=Change*Share;
            for(int x=0;x<FilmBands;++x) Lip.SupplyLine->Braking[x]=float(Change*Side*Active[x]);
        };
        A.MetAt=Ta; A.MetFeed=Fa; Transfer(A,0,J/Ma);
        B.MetAt=Tb; B.MetFeed=Fb; Transfer(B,1,-J/Mb);
    }
}

void FFlood::AdvanceBreakers(float Dt,int First,FReturnAir* AfterFlow)
{
    if(Dt>0.f&&!First&&Breakers.Num()>1) MeetCrests(*this,Dt);
    for(int k=Breakers.Num()-1;k>=First;k--) {
        auto& A=Breakers[k];
        if(Dt>0.f&&A.SupplyLine) ReadFeed(A);
        A.PendingDepth=-1.f;
        A.Age+=Dt;
        const V Tip=A.TipAt(A.Age,Gravity);
        const int i=CellAt(Tip);
        // All three sheets draw against the same sloping receiver.
        // SurfaceZ falls back to the cell level outside the wet mesh.
        const bool Outlet=A.HalfHeight>0.f;
        const double FallSpeed=Gravity*double(A.Age)-A.Throw.Z-A.KickZ;
        const bool Returning=A.Age>A.Life*.37||(A.MetAt>0.&&FallSpeed>0.);
        const double Under=i>=0&&Returning?SurfaceZ(Tip-Origin,i)-Tip.Z:0.;
        bool Touch=Under>0.;
        // The hull can launch under a passing crest. While rising out
        // of it the film has not returned. A steeper face closing on
        // the tip still catches it, even before the ballistic apex.
        if(Touch&&!Outlet&&A.FeedDepth<=0.f&&A.Flow.Z>FallSpeed&&Dt>0.f) {
            const V Prior=A.TipAt(FMath::Max(0.f,A.Age-Dt),Gravity);
            const int From=CellAt(Prior);
            if(RunoutFraction(From)>0.f&&SurfaceZ(Prior-Origin,From)-Prior.Z>Under) Touch=false;
        }
        if(Touch&&Outlet&&A.Age<A.Life*.5) {
            // The jet can rise out of the falling surface downstream.
            // Look only as far as the open segment checked by MeasureBreach,
            // and never past the apex of this parcel's pressure-driven arc.
            const double Flight=FMath::Min(.5*A.Life,Width/A.Throw.Size2D());
            if(Flight>A.Age) {
                const V Exit=A.Foot+(A.Flow+A.Throw-Up*(.5*Gravity*Flight))*Flight;
                const int Receiver=CellAt(Exit);
                if(Receiver>=0&&Bed[Receiver]<450.f&&Exit.Z>SurfaceZ(Exit-Origin,Receiver)) Touch=false;
            }
        }
        // The life at release predicts the crossing of a moving pool.
        // On a falling face, continue the same arc to its new waterline
        // only if the entire extra span still clears the structure.
        if(!Outlet&&A.FeedDepth>0.f&&A.Age>=A.Life&&!Touch&&RunoutFraction(i)>0.f) {
            const double Gap=Tip.Z-SurfaceZ(Tip-Origin,i);
            const double Down=Gravity*A.Age-A.Throw.Z-A.KickZ;
            if(Gap>0.&&Down>0.) {
                const double Left=2.*Gap/(Down+FMath::Sqrt(Down*Down+2.*Gravity*Gap));
                const V Run=Flat(A.Flow+A.Throw);
                // A local level can correct a sub-cell crossing. Beyond
                // the receiving column the surface is independent, and
                // the expired sheet cannot seed another pressure pulse.
                const double Extra=A.Age-A.Life+Left;
                const V Edge=(Up^Dir(Run))*(FilmSpan*A.HalfWidth);
                if((Run*Extra).SizeSquared()<=FMath::Square(Width)&&
                   ClearCrestRun(*this,A.Foot+Run*A.Life,Run,Extra,Edge))
                    A.Life=float(A.Age+Left);
            }
        }
        const bool Expired=A.Age>A.Life&&!(Outlet&&RunoutFraction(i)>0.f);
        if(Touch&&Outlet&&!Expired) {
            // The centre may be underwater while the upper half
            // crosses the pool. Check the actual leading knot halfway
            // from the centre to the top, at its own pressure head.
            const double Rise=.5*A.HalfHeight;
            const double Ratio=FMath::Sqrt(FMath::Max(.0,1.-2.*Gravity*Rise/A.Throw.SizeSquared()));
            const double Rib=FMath::Sin(5.5+A.Phase)+.6*FMath::Cos(4.5+A.Phase);
            const V Peak=A.Foot+A.Flow*A.Age+SlitTravel(A,Gravity,A.Age,Rise,Ratio,Up^Dir(A.Throw),0.,Rib);
            const int HighCell=CellAt(Peak);
            if(HighCell>=0&&Bed[HighCell]<450.f) {
                const double Surface=SurfaceZ(Peak-Origin,HighCell);
                const double Fall=A.Foot.Z+A.Flow.Z*A.Age+Rise-Surface;
                // Past the launch level both lanes must be open. Keep
                // only the part of the upper arc that still carries film.
                if(Peak.Z>Surface&&(A.Age<=A.Life||(Fall>Rise&&RunoutFraction(HighCell)>0.f&&
                   SlitAge(A.Age,A.Throw.Z*Ratio,Fall,Gravity)<FilmEnd))) Touch=false;
            }
        }
        if(!Outlet&&A.FeedDepth>0.f&&Returning&&FallSpeed>0.&&Dt>0.f&&RunoutFraction(i)>0.f) {
            A.FallDt=FMath::Min(Dt,float(A.Age-A.MetAt));
            const double StepTime=A.FallDt;
            const V Prior=Tip-Flat(A.Flow+A.Throw)*StepTime+Up*((FallSpeed-.5*Gravity*StepTime)*StepTime);
            const int Previous=CellAt(Prior);
            A.StartGap=Previous<0?-1.:Prior.Z-SurfaceZ(Prior-Origin,Previous);
        } else A.FallDt=0.f;
        if(i<0||Expired||Bed[i]>Tip.Z+12||Touch) {
            const bool Landing=Touch&&!Outlet&&A.FeedDepth>0.f&&RunoutFraction(i)>0.f;
            // A free bow sheet can disperse above a receding trough.
            // Retire it without aerating the cell below. The outlet
            // retains its separate discharge and obstruction rules.
            EndBreaker(k,Tip,Touch||Outlet?i:INDEX_NONE,Landing,Dt,AfterFlow);
        }
    }
    // A landing frees its launch slot immediately. Keep at most one
    // mesh worth of airborne tails, newest first in priority.
    if(FallingFilm.Num()>BreakerLimit) FallingFilm.RemoveAt(0,FallingFilm.Num()-BreakerLimit,EAllowShrinking::No);
}


// A strip of width D gathers one initial mass per D of travel relative
// to the water. With momentum fixed, (1+x/D) dx/dt = launch slip.
// Integrate the launch component only. Curl already carries both the
// parcel and its surrounding current, including the return after apex.
FFlood::FRing::FLoadedLip FFlood::FRing::Entrain(double Time,double G) const
{
    if(LaunchSlip.IsZero()||Ejection<=0.f||Radius<=0.f) return {};
    const double Apex=Ejection/G;
    const double Duration=Time<=Apex?Time:Apex*(2.-FMath::Exp(1.-Time/Apex));
    const V Run=LaunchSlip*Duration;
    const double Diameters=Run.Size()/(2.*Radius);
    // The free fingers are exposed on just their underside.
    const double BaseMass=FMath::Sqrt(1.+2.*Diameters);
    const double TipMass=FMath::Sqrt(1.+Diameters);
    const double BaseTravel=2./(1.+BaseMass);
    const double Extra=2./(1.+TipMass)-BaseTravel;
    return {Run*(1.-BaseTravel),Run*Extra,1./BaseMass,1./TipMass,2.*Radius*Diameters*Extra};
}

// The incident drop displaces a sheet of street water. Its lip travels
// out and up until gravity returns each spoke to the local free surface.
void FFlood::DrawCrowns()
{
    constexpr int Spokes=2*FRing::TipCount,Rows=7,Limit=14;
    struct FCrown { const FRing* Wave; FRing::FLoadedLip Load; };
    TArray<FCrown,TInlineAllocator<Limit>> Active;
    for(const auto& Wave:Rings) {
        if(Wave.Ejection<=0.||Wave.Age*Gravity>=2.52*Wave.Ejection) continue;
        const auto Load=Wave.Entrain(Wave.Age,Gravity);
        const int Cell=CellAt(Origin+Wave.Point-Load.Lag);
        if(Cell<0||H[Cell]<.36) continue;
        Active.Add({&Wave,Load});
        if(Active.Num()==Limit) break;
    }
    const auto* Prev=Sheet->GetProcMeshSection(4);
    const bool Init=!Prev||Prev->ProcVertexBuffer.IsEmpty();
    if(Active.IsEmpty()) {
        if(!Init&&Sheet->IsMeshSectionVisible(4)) Sheet->SetMeshSectionVisible(4,false);
        return;
    }
    // UE converts every vertex in the section on the render thread,
    // including transparent slots. Keep one smaller buffer for sparse
    // returns. A dense shower expands it once and keeps the same film.
    const int Previous=Init?0:Prev->ProcVertexBuffer.Num()/(Spokes*Rows);
    const int Slots=FMath::Max(Previous,Active.Num()<=8?8:Limit);
    const int Count=Spokes*Rows*Slots;
    TArray<V> Vert,NormalsOut;
    TArray<FVector2D> Tex;
    TArray<FColor> Ink;
    TArray<int32> Faces;
    Vert.SetNumZeroed(Count);
    NormalsOut.Init(Up,Count);
    Tex.SetNumZeroed(Count);
    Ink.Init(FColor(0,128,128,0),Count);
    if(Slots!=Previous) {
        Faces.Reserve(6*Spokes*(Rows-1)*Slots);
        for(int k=0;k<Slots;k++) for(int y=1;y<Rows;y++) for(int x=0;x<Spokes;x++) {
            const int a=(k*Rows+y)*Spokes+x,b=a-x+(x+1)%Spokes;
            // Spokes run counterclockwise and successive rings rise
            // outwards. Face the air like the authored lip normals.
            Faces.Append({a-Spokes,b-Spokes,a,b-Spokes,b,a});
        }
    }
    // One writer per crown. Its spokes read the finished sheet and
    // write seven rows in a disjoint block. Publish only after joining.
    ParallelFor(TEXT("WaterCrowns"),Active.Num(),1,[this,&Active,&Vert,&NormalsOut,&Tex,&Ink](int k) {
        const auto& Wave=*Active[k].Wave;
        const auto& Load=Active[k].Load;
        const V Base=Wave.Point-Load.Lag;
        const double t=Wave.Age;
        const double Drop=Gravity*t*.5;
        const double Speed=Wave.Ejection;
        const double Travel=(.29*Speed+.34*Wave.Speed)*t;
        const int Centre=CellAt(Origin+Base);
        const double Height=SurfaceZ(Base,Centre);
        // A loaded rim follows the local water even when the centre
        // is deep in the impact hollow. Require overlapping open columns
        // along each spoke, including both neighbours across a corner.
        const bool Contact=!Wave.Upstream.IsZero();
        const int RootCell=Contact&&RunoutFraction(Centre)>0.f?Centre:INDEX_NONE;
        auto SharesWater=[this](int From,int To) {
            const int DX=To%N-From%N,DY=To/N-From/N;
            if(FMath::Abs(DX)>1||FMath::Abs(DY)>1||RunoutFraction(To)<=0.f) return false;
            float Bottom=FMath::Max(Bed[From],Bed[To]);
            float Top=FMath::Min(Bed[From]+H[From],Bed[To]+H[To]);
            if(DX&&DY) for(int Neighbour:{From+DX,To-DX}) {
                if(RunoutFraction(Neighbour)<=0.f) return false;
                Bottom=FMath::Max(Bottom,Bed[Neighbour]);
                Top=FMath::Min(Top,Bed[Neighbour]+H[Neighbour]);
            }
            return Bottom<Top;
        };
        const double Free=Wave.ReleasedTips&&t>0.?FMath::Max(0.,1.-Wave.PinchTime(Gravity)/t):0.;
        for(int x=0;x<Spokes;x++) {
            const double Phi=x*(2.*PI/Spokes);
            auto Lip=Wave.Lip(Phi);
            if(Free>0.) {
                // Keep all pre-release travel. Beyond the pinch only
                // the pressure-driven web remains. Interpolate release
                // at the spoke between two sampled jets, including wrap.
                const double Share=Wave.TipShare(.5*x);
                const double Gone=Lip.Jet*Share*Free;
                Lip.Jet-=Gone;
                Lip.Height-=FRing::JetRise*Gone;
            }
            const V Out=Lip.Out;
            const double Edge=Lip.Seat+Travel;
            V AcrossLip=Out;
            if(Wave.BeamAspect>1.) {
                // Correct the radial normal by -d(Seat)/dPhi / Edge.
                const V Tangent=Up^Out;
                const double Gradient=(Wave.BeamAspect-1./Wave.BeamAspect)*(Out|Wave.Upstream)*(Tangent|Wave.Upstream);
                AcrossLip+=Tangent*(Gradient*FMath::Square(Lip.Seat/Wave.Radius)*Lip.Seat/Edge);
            }
            const double Pull=Load.Stretch(Lip);
            const double Crest=t*FMath::Max(0.,Speed*Lip.Height-Drop);
            const double Return=FMath::Max(.001,2.*Speed*Lip.Height/Gravity);
            const double Drain=FMath::SmoothStep(.49,1.,t/Return);
            const double Foam=FMath::SmoothStep(.14,3.8,Crest)*(.43+.57*Lip.Jet)*(1.-.49*Drain);
            int PreviousCell=RootCell;
            double RootLevel=Height;
            bool Connected=true;
            for(int y=0;y<Rows;y++) {
                const double U=double(y)/(Rows-1);
                const double Span=Edge*Lip.Footprint(U)+Pull*U*U;
                const V Pt=Base+Out*Span;
                const int Cell=CellAt(Origin+Pt);
                const int Id=(k*Rows+y)*Spokes+x;
                bool Wet=Connected&&Cell>=0&&H[Cell]>=.12;
                if(Wet&&PreviousCell!=INDEX_NONE&&Cell!=PreviousCell) {
                    Wet=SharesWater(PreviousCell,Cell);
                    PreviousCell=Cell;
                }
                const double Surface=Wet?SurfaceZ(Pt,Cell):Height;
                if(!Wet||(PreviousCell==INDEX_NONE&&FMath::Abs((Contact?Surface:Bed[Cell]+H[Cell])-Height)>20.)) {
                    if(Contact) Connected=false;
                    Vert[Id]=Pt+Up*Height;
                    continue;
                }
                // During a stroke the middle of the impact is a hollow.
                // Launch from the shoulder of the displaced water. As the
                // spray returns, meet the surface below its new position.
                if(Contact&&y==0) RootLevel=Surface;
                const double Level=FMath::Lerp(Surface,RootLevel,U*(1.-Drain));
                Vert[Id]=Pt+Up*(Level-.68+(Crest+1.5)*U);
                const double Slope=Edge*Lip.Spread*(.13+2.*Lip.Slant()*U)+2.*Pull*U;
                NormalsOut[Id]=(Up*Slope-AcrossLip*(Crest+1.5)).GetSafeNormal();
                Tex[Id]=FVector2D(Pt.X*.019,Pt.Y*.019+.89*U);
                // The web between the fingers tears first. Keep a
                // coherent meniscus until the falling rim meets its wave.
                const double Holes=FMath::SmoothStep(.42,.98,U+Drain*.25-Lip.Jet*.57);
                const double Margin=FMath::SmoothStep(.71,1.,U);
                const double Broken=Holes*(1.-Margin*Drain*.57);
                // The same pocket of entrained air is spread over a longer arc.
                const double Coverage=Contact?Lip.Seat*Lip.Footprint(U)/Span:1.;
                Ink[Id]=FColor(88.+119.*U,128,128,(157.+79.*Margin)*Foam*(1.-.91*Broken)*Coverage);
            }
        }
    });
    if(Slots!=Previous) Sheet->CreateMeshSection(4,Vert,Faces,NormalsOut,Tex,Ink,{},false);
    else Sheet->UpdateMeshSection(4,Vert,NormalsOut,Tex,Ink,{});
    if(Init) {
        // A sparse rim rides above the reflecting water. Inherit
        // the airborne pass and leave the full optical path below.
        if(auto* SprayFilm=Cast<Mat>(Sheet->GetMaterial(2))) {
            auto* Film=Mat::Create(SprayFilm->Parent,Sheet);
            Film->CopyParameterOverrides(SprayFilm);
            Film->SetScalarParameterValue(TEXT("Atomised"),.63f);
            Film->SetScalarParameterValue(TEXT("Opacity"),.42f);
            Film->SetScalarParameterValue(TEXT("Bubble"),1.92f);
            Film->SetScalarParameterValue(TEXT("EdgeDepth"),2.1f);
            Film->SetVectorParameterValue(TEXT("Absorption"),FLinearColor(.17f,.22f,.26f));
            Film->SetVectorParameterValue(TEXT("Scatter"),FLinearColor(.26f,.312f,.344f));
            Sheet->SetMaterial(4,Film);
        }
    }
    if(!Sheet->IsMeshSectionVisible(4)) Sheet->SetMeshSectionVisible(4,true);
}

void FFlood::DrawBreakers(const V& Eye)
{
    const int Strips=FMath::Min(BreakerLimit,Breakers.Num()+FallingFilm.Num());
    const int Overflow=Breakers.Num()+FallingFilm.Num()-Strips;
    if(!Strips) {
        if(BreakersActive) Sheet->SetMeshSectionVisible(2,false);
        BreakersActive=false;
        return;
    }
    constexpr int Across=FBreaker::Bands,Along=FilmRows;
    auto* Existing=Sheet->GetProcMeshSection(2);
    const bool Init=!Existing||Existing->ProcVertexBuffer.IsEmpty();
    const int Previous=Init?0:Existing->ProcVertexBuffer.Num()/(Across*Along);
    const int Slots=FMath::Max(Previous,((Strips+15)/16)*16);
    const int Count=Across*Along*Slots;
    const bool Rebuild=Init||Existing->ProcVertexBuffer.Num()!=Count;
    auto* Published=Rebuild?nullptr:Existing->ProcVertexBuffer.GetData();
    TArray<V> MeshPoints,Direction;
    TArray<FProcMeshTangent> FilmAxes;
    TArray<FColor> Tint;
    TArray<FVector2D> ST,Columns;
    TArray<int32> Index;
    MeshPoints.SetNumUninitialized(Count);
    if(Rebuild) {
        Direction.SetNumUninitialized(Count);
        FilmAxes.SetNumUninitialized(Count);
        Columns.SetNumUninitialized(Count);
    }
    // Like the pool bands, keep the frame in the live vertex buffer
    // on updates. Each worker owns a disjoint range until the upload.
    auto WriteFrame=[&](int At,const V& Slope,const V& AxisU,const FVector2D& Limits) {
        if(Published) {
            Published[At].UV2=Limits;
            Published[At].Normal=Slope;
            Published[At].Tangent=FProcMeshTangent(AxisU,false);
        } else {
            Columns[At]=Limits;
            Direction[At]=Slope;
            FilmAxes[At]=FProcMeshTangent(AxisU,false);
        }
    };
    Tint.SetNumUninitialized(Count);
    ST.SetNumUninitialized(Count);
    for(int i=Strips*Across*Along;i<Count;i++) {
        MeshPoints[i]=V::ZeroVector;
        WriteFrame(i,Up,V::ForwardVector,FVector2D::ZeroVector);
        Tint[i]=FColor(0,128,128,0);
        ST[i]=FVector2D::ZeroVector;
    }
    if(Rebuild) {
        Index.Reserve(Slots*(Across-1)*(Along-1)*6);
        for(int k=0;k<Slots;k++)
            for(int y=1;y<Along;y++) for(int x=1;x<Across;x++) {
                int i=(k*Along+y)*Across+x;
                Index.Append({i-Across-1,i-Across,i-1,i-Across,i,i-1});
            }
    }
    // Each lip owns a disjoint span of the mesh. Read the completed
    // water field and join all workers before uploading the section.
    struct FEnd {float Down,Cover;};
    FEnd Faces[BreakerLimit][Across]{};
    const V Viewer=Eye-Origin;
    auto BuildStrip=[this,&MeshPoints,&WriteFrame,&ST,&Tint,&Faces,Viewer](int k,FBreaker& A) {
        int Id=k*Across*Along;
        const V SprayAxis=Flat(A.Throw).GetSafeNormal(1.e-6,V::ForwardVector);
        const V Side=Up^SprayAxis;
        const V Base=A.Foot+A.Flow*A.Age;
        double T=A.Age/A.Life;
        if(A.HalfHeight>0.f) {
            // Let the same column lose cohesion on its actual descent.
            // Neither the launch speed nor the finite feed changes.
            const V Tip=Base+(A.Throw-Up*(.5*Gravity*A.Age))*A.Age;
            const int Under=CellAt(Tip);
            if(RunoutFraction(Under)>0.f) {
                const double Fall=Base.Z-SurfaceZ(Tip-Origin,Under);
                if(Fall>0.) T=SlitAge(A.Age,A.Throw.Z,Fall,Gravity);
            }
        }
        const double Radius=A.HalfWidth*(1.+FilmSpread*T);
        const double Cut=FMath::Max(31.,Radius*1.35);
        // Each breaker draws on one finite pulse from the crest.
        // Once one diameter of the source has passed the lip, the
        // trailing strand also flies free. Keep the leading trajectory.
        const double Speed=A.Throw.Size();
        // Keep the bubbles small enough for a thin wake. The pitch
        // belongs to the source, so spreading water carries the same
        // cells through the apex without sliding over the surface.
        const double LacePitch=FMath::Clamp(4.*A.HalfWidth,76.,1./.0031);
        const bool Slit=A.HalfHeight>0.f;
        // In the moving crest frame only the upturned flux can fold
        // air into the feed. Width and depth cancel in their ratio.
        // Keep this release ratio with the parcel through its apex.
        const double RollFlux=A.FeedDepth>0.f?A.Throw.Z/FMath::Max(1.e-8,A.Throw.Size2D()):0.;
        const double Feed=A.Pulse(Speed);
        const double Tail=A.Age>0.f?1.-Feed/A.Age:0.;
        // A vertical opening carries water through its measured
        // width. Only the horizontal velocity crosses that plane.
        const double Column=Slit?2.*A.HalfWidth:A.FeedDepth;
        const double Through=Slit?A.Throw.Size2D():Speed;
        const double PatchArea=Feed*Through*(2.*(Slit?A.HalfHeight:A.HalfWidth))/((Along-1)*(Across-1));
        // Life bounds the launch. After the tip hits, the remaining
        // film belongs to the parcels that have yet to reach the pool.
        const bool SourceExpired=A.FeedDepth>0.f&&A.ReturnedAt==0.f&&A.Age>=A.Life;
        // Resolve the shortest corrugation with more than two points
        // per period. Carry each filament's phase from its own release.
        // Factor is the mixed fraction on a slit and the remaining
        // fraction of the optical path on a spreading wave.
        struct FFilm {float Gap,Cover,Factor;};
        FFilm Film[Along*Across];
        double Rib[Across],Drop[Across],Head[Across],RiseScale[Across],Centre[Across];
        double BandFeed[Across],Detached[Across],Delivery[Along*Across];
        constexpr int HalfFan=Along/2;
        struct FJetSpeed {double AtKnot,AcrossPanels;};
        FJetSpeed JetSpeed[HalfFan+1][Across];
        const bool VariableHead=Slit&&!A.Changes.IsEmpty();
        for(int x=0;x<Across;x++) {
            BandFeed[x]=Feed;
            for(const auto& Mark:A.Changes) if(!(Mark.Open&(1u<<x))) {
                BandFeed[x]=FMath::Min(Feed,double(Mark.Age));
                break;
            }
            Detached[x]=A.Age>0.f?FMath::SmoothStep(.0,FilmFree,1.-BandFeed[x]/A.Age):0.;
            const double S=2.*x/(Across-1)-1.;
            Rib[x]=.6*FMath::Cos(9.*S+A.Phase);
            // Resolve the release plane from the centre to each
            // flank. Lift squared and liquid supply scale with head.
            const auto& Edge=A.Inlet[S>0.?1:0];
            // The crest is a local maximum. Match its horizontal
            // tangent from both flanks. Opposite samples within one
            // half still sum to one, preserving its mean depth and
            // lift head even at the discrete knot spacing.
            const double Flank=FMath::SmoothStep(.0,1.,FMath::Abs(S));
            Centre[x]=1.-Flank;
            Drop[x]=Flank*Edge.Drop;
            Head[x]=FMath::Lerp(1.,double(Edge.Head),Flank);
            // At a slit the same pressure head drives both the
            // ballistic arc and the discharge of this height band.
            RiseScale[x]=Slit?FMath::Sqrt(FMath::Max(.0,1.-2.*Gravity*(S*A.HalfHeight)/(Speed*Speed))):
                FMath::Sqrt(Head[x]);
            if(!VariableHead) continue;
            // Both wings sample the same release times. Integrate the
            // speed over this height's finite feed once. A change at a
            // knot affects the next parcel, never the one already free.
            double JetTime[HalfFan+1],Integrated[HalfFan+1];
            double PreviousMark=0.,PaidOut=0.,BandSpeed=RiseScale[x];
            int NextChange=0;
            for(int j=0;j<=HalfFan;++j) {
                JetTime[j]=BandFeed[x]*FMath::Square(double(j)/HalfFan);
                while(NextChange<A.Changes.Num()&&A.Changes[NextChange].Age<JetTime[j]) {
                    const auto& Mark=A.Changes[NextChange++];
                    PaidOut+=(Mark.Age-PreviousMark)*BandSpeed;
                    PreviousMark=Mark.Age;
                    BandSpeed=FMath::Sqrt(FMath::Max(.0,1.-2.*Gravity*(S*A.HalfHeight+Mark.LostHead)/(Speed*Speed)));
                }
                JetSpeed[j][x].AtKnot=BandSpeed;
                Integrated[j]=PaidOut+(JetTime[j]-PreviousMark)*BandSpeed;
            }
            for(int j=0;j<=HalfFan;++j) {
                const int Earlier=j?j-1:0,Later=FMath::Min(j+1,HalfFan);
                const double JetSpan=JetTime[Later]-JetTime[Earlier];
                JetSpeed[j][x].AcrossPanels=JetSpan>0.?(Integrated[Later]-Integrated[Earlier])/JetSpan:0.;
            }
        }
        for(int y=0;y<Along;y++) {
            const double U=double(y)/(Along-1);
            // Trace the leading face across both free edges. The
            // centre is the oldest parcel. Its wings are still fed
            // from the mouth until this pulse leaves the slot.
            const double Wing=2.*U-1.;
            const double Progress=Slit?1.-Wing*Wing:U;
            // A slit splits one feed between two wings. A panel
            // spans half the change in Wing squared, not a uniform
            // time step. Average the two adjacent panel intervals
            // at a knot, using one interval at each free edge.
            constexpr double WingStep=2./(Along-1);
            const double FeedWeight=y==0||y==Along-1?2.-WingStep:FMath::Max(WingStep,2.*FMath::Abs(Wing));
            const double Shed=Feed*(1.-Progress);
            const double FeedRise=A.SourceLift(Shed,Speed);
            // Use distance along the launch, including the vertical
            // component. Projecting on the road crushed the entire
            // length of an upright splash into a single texel row.
            const V ReleasePoint=A.Foot-Origin-SprayAxis*(Speed*Shed);
            const double Release=FMath::SmoothStep(0.,FilmFree,FMath::Lerp(Tail,1.,U));
            const FFilmBend Bend(A.Phase,BandFeed,Rib,Progress);
            for(int x=0;x<Across;x++,Id++) {
                const double S=2.*x/(Across-1)-1.;
                const double Ridge=Bend.Ridges[x];
                const double Lower=Drop[x]-Centre[x]*FeedRise;
                const double ReleasedAt=BandFeed[x]*(1.-Progress);
                const double Time=A.Age-ReleasedAt;
                const int WingIndex=FMath::Abs(y-HalfFan);
                const double SpeedRatio=VariableHead?JetSpeed[WingIndex][x].AtKnot:RiseScale[x];
                if(Slit) {
                    const double PanelSpeed=VariableHead?JetSpeed[WingIndex][x].AcrossPanels:SpeedRatio;
                    Delivery[y*Across+x]=BandFeed[x]*Through*(2.*A.HalfHeight)*PanelSpeed*FeedWeight/((Along-1)*(Across-1));
                }
                const double Fraction=Bend.Fraction(x,S,A);
                const double Deflection=Slit?0.:A.MeetRise(A.Age,ReleasedAt,x);
                V D;
                if(Slit) {
                    D=SlitTravel(A,Gravity,Time,S*A.HalfHeight,SpeedRatio,Side,Wing,Ridge);
                } else {
                    D=Bend.Flight(A,Side,x,Time,Fraction,RiseScale[x],.5*Gravity*Time*Time+Lower);
                    D.Z+=Deflection;
                }
                V Pt=Base+D-Origin;
                // An ejected sheet loses its liquid connection as it
                // leaves the crest. Do not bridge the pressure drop all
                // the way down to a dry street or up to the tank rim.
                const int Cell=CellAt(Base+D);
                double Cohesion=0.,Connected=0.,Clearance=0.,BandAge=T;
                if(Cell>=0&&Bed[Cell]<450.) {
                    const double Depth=SurfaceZ(Pt,Cell);
                    const double Gap=Depth-Base.Z+Lower;
                    const double Hold=Slit?1.-Detached[x]:H[Cell]>.7?(1.-Detached[x])*(1.-FMath::SmoothStep(Cut*.37,Cut,FMath::Abs(Gap))):0.;
                    const double Anchor=Depth-FMath::Min(12.f,H[Cell]*.55f);
                    if(!Slit) Pt.Z=FMath::Lerp(Pt.Z,Anchor,Hold*(1.-Release));
                    // A falling face leaves the outer filaments in
                    // flight. Lose contact from the root out and let
                    // the detached film break up before it lands.
                    // A fed sheet contains younger parcels behind the
                    // leading tip. They break up on their own clocks.
                    // Across a tall slit the faster bottom can strike
                    // while the higher, slower bands are still aloft.
                    if(Slit&&Pt.Z>Depth&&Base.Z>Depth&&RunoutFraction(Cell)>0.f) {
                        const double Fall=Base.Z+S*A.HalfHeight-Depth;
                        if(Fall>0.) BandAge=SlitAge(Time,A.Throw.Z*SpeedRatio,Fall,Gravity);
                    }
                    const double Flight=A.FeedDepth>0.f?Time/A.Life:BandAge;
                    const double Released=FMath::SmoothStep(.14,.55,Progress);
                    const double Free=Released*(1.-FMath::SmoothStep(.41,FilmEnd,Flight));
                    Clearance=Pt.Z-Depth;
                    if(Clearance>0.) {
                        Cohesion=FMath::Lerp(Free,1.,Hold);
                        if(A.FeedDepth>0.f) Connected=FMath::Lerp(Released,1.,Hold);
                    }
                }
                // A receding pool cannot expose water already returned to it.
                bool Spent=SourceExpired||ParcelReturned(A,Gravity,Time,D.Z,x);
                if(!Spent&&A.ReturnedAt>0.f&&Time>=A.ReturnedAt&&A.SupplyLine) {
                    auto& Entered=A.SupplyLine->Entered[y];
                    const uint16 Strand=uint16(1u<<x);
                    // The front always follows the first release. Other rows
                    // still sample later water until a full diameter has left.
                    Spent=Clearance<=0.||RunoutFraction(Cell)<=0.f;
                    if(Spent&&(y==Along-1||A.Age*Speed>=2.*A.HalfWidth)) Entered|=Strand;
                    Spent|=(Entered&Strand)!=0;
                }
                if(Spent) Cohesion=Connected=0.;
                MeshPoints[Id]=Pt;
                // Label spray by its point of release. The crest can
                // turn under itself without dragging texture backwards.
                const V Label=ReleasePoint+Side*(A.HalfWidth*S);
                ST[Id]=Slit?FVector2D((A.Foot-Origin|Side)+Wing*BandFeed[x]*Speed,A.Foot.Z+S*A.HalfHeight)*.0031:
                    FVector2D(Label.X,Label.Y)/LacePitch;
                const double Fade=1.-FMath::SmoothStep(.67+.08*Ridge,1.,Slit?FMath::Abs(Wing):U);
                const double Density=FMath::Clamp((1.-S*S)*(1.-BandAge*BandAge)*(.67+.34*Ridge)*Fade*.62,0.,1.);
                // Fade the mist and slit spray into the pool. The rolling
                // column already loses its submerged path to Wet.Gap.
                const double SprayCover=Cohesion*FMath::SmoothStep(.0,FMath::Min(6.,.17*Radius),Clearance);
                Tint[Id]=FColor(FMath::Clamp(68.+122.*Progress+Ridge*54.,0.,255.),128,128,255*Density*SprayCover);
                if(Slit) {
                    // The free edge mixes first. The core stays clear
                    // until transverse motion carries air in from the
                    // sides. SlitTravel supplies the lateral speed per
                    // unit width. Each parcel starts at its own release.
                    const double Shear=SlitShear*Through*Time*SpeedRatio/Width;
                    const double Mixed=(SlitShear*Wing*Wing+Shear*Shear)/(1.+Shear*Shear);
                    Tint[Id].R=uint8(Tint[Id].R*Mixed);
                    Tint[Id].A=uint8(Tint[Id].A*Mixed);
                    // The exposed ribbon has a liquid path until it
                    // breaks apart. Reuse its original release and
                    // immersion mask, including the free edges.
                    Film[y*Across+x]={float(Clearance),float((1.-S*S)*Fade*SprayCover),float(Mixed)};
                } else if(A.FeedDepth>0.f) {
                    // A breaking wave carries clear water beneath its
                    // aerated rim. The foam rolls back down the face as
                    // each strand passes its own ballistic apex.
                    const double Launch=A.Throw.Z*FMath::Sqrt(Fraction)*RiseScale[x];
                    const double Apex=Launch/Gravity;
                    double Turn=0.;
                    if(Deflection==0.) {
                        if(Apex>0.) Turn=FMath::SmoothStep(1.,2.,Time/Apex);
                    } else {
                        // Free fall speed scales with the square root of the
                        // drop from the apex. A hit on ascent removes head.
                        // A hit on descent changes only the drop so far.
                        const double Kick=Deflection/(A.Age-A.MetAt);
                        const double Before=Launch-Gravity*(A.MetAt-ReleasedAt);
                        const double Rise=(Launch*Launch+(Kick<0.?Kick*(2.*Before+Kick):0.))/(2.*Gravity);
                        if(Gravity*Time>Launch+Kick&&Rise>0.) {
                            const double Fallen=FMath::Clamp(1.-(D.Z+Lower)/Rise,0.,1.);
                            Turn=FMath::SmoothStep(0.,1.,FMath::Sqrt(Fallen));
                        }
                    }
                    const double Lip=FMath::SmoothStep(.24,.74,Progress+.08*Ridge);
                    const double Air=FMath::Lerp(Lip*FMath::Min(1.,RollFlux*RiseScale[x]),1.,Turn);
                    Tint[Id].R=uint8(255.*Air);
                    // The same amount of water spreads as a thin sheet
                    // while connected. As it breaks, the taper becomes
                    // open space between clumps instead.
                    const double Clumps=(1.-S*S)*Connected;
                    const double Cover=Clumps+S*S*Cohesion;
                    Film[y*Across+x]={float(Clearance),float(Cover),Cover>0.?float(Clumps/Cover):0.f};
                }
            }
        }
        Id=k*Across*Along;
        for(int y=0;y<Along;++y) for(int x=0;x<Across;++x,++Id) {
            const int Ahead=Id+(y+1<Along?Across:0),Behind=Id-(y?Across:0);
            const int Right=Id+(x+1<Across?1:0),Left=Id-(x?1:0);
            const V Run=MeshPoints[Ahead]-MeshPoints[Behind];
            const V WidthVector=MeshPoints[Right]-MeshPoints[Left];
            const V Patch=Run^WidthVector;
            const V Slope=Patch.GetSafeNormal(1.e-6,Up);
            // At a slit V is height and U increases with the wing.
            // A crest uses the launch plane. Follow +U at constant V
            // there, even when the lip turns through vertical. Both
            // maps preserve the order of Run and WidthVector.
            V AxisU=Slit?Run:Run*(ST[Right].Y-ST[Left].Y)-WidthVector*(ST[Ahead].Y-ST[Behind].Y);
            AxisU=V::VectorPlaneProject(AxisU,Slope);
            if(AxisU.SizeSquared()<1.e-16)
                AxisU=(FMath::Abs(Slope.Z)<.9?Up:V::RightVector)^Slope;
            FVector2D Limits=FVector2D::ZeroVector;
            // The same parcel covers more area when adjacent filaments
            // diverge. Account for the one-sided stencil at each rim.
            // Detached spray continues on its own trajectories.
            const double Supply=(Slit?Delivery[y*Across+x]:PatchArea)*(x&&x+1<Across?2.:1.)*(y&&y+1<Along?2.:1.);
            const double Area=Patch.Size();
            const double Share=Area>Supply?Supply/Area:1.;
            if(Column>0.) {
                // Stretch thins the incoming column. Once it rejoins
                // the water the main surface owns the optical path.
                const auto& Wet=Film[y*Across+x];
                const double Air=Tint[Id].R/255.;
                // Clear film stretches by thinning. At the aerated edge
                // the same stretch opens gaps between clumps. Their area
                // times path still fits the supplied volume per vertex.
                // Shear splits a pressure jet into clumps. Foam colour
                // changes extinction inside them, not the area they fill.
                const double Fill=FMath::Lerp(1.,Share,Slit?double(Wet.Factor):Air);
                // Limit the original column before spreading it. The
                // product of path and cover also holds in a small gap.
                const double Path=FMath::Min(double(Wet.Gap),Column*Head[x]*Share/FMath::Max(Fill,1.e-8))*
                    (Slit?1.:double(Wet.Factor));
                // Same centimetre extinction as the sheet and the
                // aerated contact meniscus, with no second water pass.
                const double Optical=FMath::Max(.0,Path)*(.0098+.011*Air+.62*Air*Air);
                const double Transmission=FMath::Pow(2.,-Optical);
                Tint[Id].A=uint8(FMath::Lerp(255.*Wet.Cover*Fill,Tint[Id].A*Share,Transmission));
                // Between rafts of bubbles the same column is clear water.
                // Keep its two extinction limits separate from the mist.
                if(!Slit&&Path>0.&&Wet.Cover>0.f)
                    Limits=FVector2D(1.-FMath::Pow(2.,-.0098*Path),1.-Transmission)*(Wet.Cover*Fill);
                if(y==Along-1) {
                    // SpraySheet is two-sided. Only close the silhouette
                    // where the top and the outward end both face the eye.
                    // Never look through two copies of the same column.
                    const V Look=Viewer-MeshPoints[Id];
                    // The last top triangle at each segment uses the
                    // previous row on its right. A mean knot normal can
                    // expose the back of a folded neighbour.
                    auto Outside=[&](int LeftTip) {
                        const V Edge=MeshPoints[LeftTip+1]-MeshPoints[LeftTip];
                        const V LastRun=MeshPoints[LeftTip+1]-MeshPoints[LeftTip+1-Across];
                        return ((Edge^Up)|Look)>0.&&((LastRun^Edge)|Look)>0.;
                    };
                    const bool Open=!Slit&&A.ReturnedAt==0.f&&Path>0.&&x>0&&x+1<Across&&Outside(Id-1)&&Outside(Id);
                    Faces[k][x]=Open?FEnd{float(Path),float(Wet.Cover*Fill)}:FEnd{};
                }
            } else if(Area>Supply) Tint[Id].A=uint8(Tint[Id].A*Share);
            WriteFrame(Id,Slope,AxisU.GetSafeNormal(1.e-16),Limits);
        }
    };
    ParallelFor(TEXT("WaterBreakers"),Strips,8,[this,&BuildStrip,Overflow](int k) {
        BuildStrip(k,k<Breakers.Num()?Breakers[k]:FallingFilm[k-Breakers.Num()+Overflow]);
    });
    // Inspect the finished colours after the worker join. A strip with
    // zero coverage at every knot cannot contribute between them.
    // Lend only this upload slot. Its launch keeps ageing normally.
    if(Overflow>0) {
        int Vacant[BreakerLimit],Available=0;
        for(int k=Breakers.Num()-1;k>=0&&Available<Overflow;--k) {
            int i=0;
            while(i<Across*Along&&!Tint[k*Across*Along+i].A) ++i;
            if(i==Across*Along) Vacant[Available++]=k;
        }
        if(Available) ParallelFor(TEXT("WaterRunout"),Available,4,[this,&BuildStrip,&Vacant,&Faces,Overflow](int j) {
            const int Lent=Vacant[j];
            BuildStrip(Lent,FallingFilm[Overflow-1-j]);
            // This slot no longer describes Breakers[Lent]. A falling
            // tail has no leading face, even when its centre is clear.
            for(auto& End:Faces[Lent]) End=FEnd{};
        });
    }
    // Show the cut face of the last half-panel using only clear
    // strips left over after the returning film. Its top edge stays
    // at the simulated tip. The cap reaches no deeper than its path.
    static_assert(Along==9);
    constexpr int Points=Along*Across;
    struct FClaim {int Source; double Size;};
    TArray<FClaim,TInlineAllocator<BreakerLimit>> Claims;
    int Empty[BreakerLimit],Spare=0;
    for(int k=0;k<FMath::Min(Slots,BreakerLimit);++k) {
        const int Nose=(k+1)*Points-Across;
        double Size=0.;
        for(int x=1;x<Across-1;++x) {
            const auto& End=Faces[k][x];
            if(End.Down>0.&&(Faces[k][x-1].Down>0.||Faces[k][x+1].Down>0.))
                Size+=End.Down*End.Cover*V::Dist2D(MeshPoints[Nose+x-1],MeshPoints[Nose+x+1]);
        }
        if(k<Breakers.Num()&&Size>0.) Claims.Add({k,Size});
        else {
            int i=k*Points;
            while(i<(k+1)*Points&&!Tint[i].A&&
                (Published?Published[i].UV2:Columns[i]).IsZero()) ++i;
            if(i==(k+1)*Points) Empty[Spare++]=k;
        }
    }
    // If even two ends per slot do not fit, close only the excess
    // over the first omitted area. At an order swap both shares go
    // continuously to zero, regardless of the free-list order.
    const int Used=FMath::Min(Claims.Num(),2*Spare);
    double Cutoff=0.;
    if(Used&&Used<Claims.Num()) {
        Claims.Sort([](const FClaim& A,const FClaim& B){return A.Size>B.Size;});
        Cutoff=Claims[Used].Size;
    }
    for(int j=0;j<Used;++j) {
        const int k=Claims[j].Source,Nose=(k+1)*Points-Across;
        const double Fraction=1.-Cutoff/Claims[j].Size;
        const int Base=Empty[j/2]*Points,Start=Base+(j%2?6*Across:0);
        const auto& Lip=Breakers[k];
        const V Forward=Dir(Lip.Throw),Side=Up^Forward;
        const double Pitch=FMath::Clamp(4.*Lip.HalfWidth,76.,1./.0031);
        for(int x=0;x<Across;++x) {
            const int From=Nose+x;
            const auto& End=Faces[k][x];
            const V Top=MeshPoints[From];
            const V Span=MeshPoints[From+(x+1<Across)]-MeshPoints[From-(x>0)];
            const V Out=(Span^Up).GetSafeNormal(1.e-8,Forward);
            const V Axis=(Up^Out)*Side.X-Up*Forward.X;
            // Each view through the side spends at most the last
            // half-panel of water. Its projected width times this
            // chord cannot exceed the supplied area after spreading.
            const double HalfRun=.5*FMath::Max(0.,(Top-MeshPoints[From-Across])|Out);
            const double Air=Tint[From].R/255.;
            for(int r=0;r<3;++r) {
                const int At=Start+r*Across+x;
                const double Drop=.5*r*End.Down*Fraction;
                const double Path=FMath::Min(HalfRun,End.Down*Fraction-Drop);
                const double Clear=End.Cover*(1.-FMath::Exp2(-.0098*Path));
                const double Wet=End.Cover*(1.-FMath::Exp2(-Path*(.0098+.011*Air+.62*Air*Air)));
                MeshPoints[At]=Top-Up*Drop;
                ST[At]=ST[From]+FVector2D(Forward.X,Forward.Y)*(Drop/Pitch);
                Tint[At]=FColor(Tint[From].R,128,128,uint8(255.*Wet));
                WriteFrame(At,Out,Axis,FVector2D(Clear,Wet));
            }
            // Row 2 has zero remaining path. Collapse rows 3 and 4
            // each to a point, then duplicate the second seam in row
            // 5 with no ink. No triangle spans the two water bodies.
            if(!(j%2)) for(int r=3;r<Along;++r) MeshPoints[Base+r*Across+x]=MeshPoints[Nose+Across/2];
            else {
                MeshPoints[Base+4*Across+x]=MeshPoints[Nose+Across/2];
                MeshPoints[Base+5*Across+x]=Top;
            }
        }
    }
    if(Rebuild) Sheet->CreateMeshSection(2,MeshPoints,Index,Direction,ST,{},Columns,{},Tint,FilmAxes,false);
    else Sheet->UpdateMeshSection(2,MeshPoints,{},ST,Tint,{});
    if(!BreakersActive) Sheet->SetMeshSectionVisible(2,true);
    BreakersActive=true;
}
