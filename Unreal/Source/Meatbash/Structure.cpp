#include "Simulation.h"
#include "FractureBond.h"
#include "Components/PointLightComponent.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"

void FStreet::BuildFrame(int Index,int Storeys,double Rise)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_BuildFrame);
    // Posts sit just inside the facade. Floor plates stop at the column
    // joints. A post's site, corner and elevation determine its load path.
    const FSite& Building=Sites[Index];
    FPart Steel;
    Steel.Kind=FPart::Post;Steel.Finish=TEXT("oxidized");Steel.Site=Index;
    for(int Corner=0;Corner<4;Corner++) {
        Steel.Angle=Rot(0,90*Corner,0);
        V Axis=Steel.Angle.Vector(),Side=Up^Axis;
        for(int Floor=0;Floor<Storeys;Floor++) {
            double Base=410+Floor*Rise;
            Steel.Size=V(27,27,Rise-26);
            Steel.Center=Building.Center+(Axis+Side)*611+Up*(Base+Rise*.5);
            Add(Steel);
            Steel.Size=V(1188,23,26);
            Steel.Center=Building.Center+Side*611+Up*(Base+Rise-26);
            Add(Steel);
        }
    }
}

void FStreet::Redistribute(int Index)
{
    TArray<V,TInlineAllocator<4>> Seats;
    TArray<UPrimitiveComponent*> Beams;
    for(auto& [M,P]:Parts) if(P.Site==Index) {
        if(P.Kind==FPart::Column||P.Kind==FPart::Pier) Seats.Add(P.Center);
        if(P.Kind==FPart::Post) Beams.Add(M);
    }
    // Process from the foundation upwards. A post needs a seat immediately
    // below it. A lintel needs both end connections at its own elevation.
    Beams.Sort([&](const UPrimitiveComponent& A,const UPrimitiveComponent& B){
        return A.GetComponentLocation().Z<B.GetComponentLocation().Z;
    });
    TArray<V> Joints;
    for(auto* M:Beams) {
        auto& Beam=Parts[M];
        bool Vertical=Beam.Size.Z>Beam.Size.X;
        auto Supports=[&](V At){
            for(const V& Joint:Joints)
                if(FMath::Abs(Joint.Z-At.Z)<55&&V::DistSquared2D(Joint,At)<45*45) return true;
            return false;
        };
        bool Standing;
        if(Vertical) {
            V Base=Beam.Center-Up*Beam.Size.Z*.5;
            Standing=Supports(Base);
            if(Base.Z-Sites[Index].Center.Z<455)
                for(V Seat:Seats) if(V::DistSquared2D(Base,Seat)<44*44) Standing=true;
        } else {
            V D=Beam.Angle.Vector()*611;
            Standing=Supports(Beam.Center+D)&&Supports(Beam.Center-D);
        }
        if(Standing) {
            if(Vertical) Joints.Add(Beam.Center+Up*Beam.Size.Z*.5);
            continue;
        }
        // Removing a bearing supplies no angular impulse. The upper
        // deck can still be in place, only 1.5 cm from this girder.
        // Let gravity, the surviving seat and actual impacts turn it.
        ReleasePost(M,Beam);
    }
    for(auto& [M,P]:Parts) if(P.Site==Index&&P.Kind==FPart::Retained) {
        bool Supported=false;
        for(auto* Beam:Beams) {
            auto& Post=Parts[Beam];
            if(Post.Kind==FPart::Post&&Post.Size.Z>Post.Size.X&&FMath::Abs(Post.Center.Z-P.Center.Z)<60&&
                V::Dist2D(Post.Center,P.Center)<405) {Supported=true;break;}
        }
        if(!Supported) LoseBearing(M,Seats);
    }
}

bool FSite::IsRoof(const FPart& Piece) const
{
    return Piece.Deck()&&
        FMath::Abs(Piece.Center.Z-Center.Z-Size.Z)<1.;
}

// Both a live hit and a checkpoint replace the same coarse bodies.
void FSite::Resolve()
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_ResolveSite);
    Open=true;
    for(Skin* Curtain:Curtains) Curtain->DestroyComponent();
    Curtains.Reset();
    for(int i=0;i<Instances.Num();i++) {
        auto& Pair=Instances[i];
        if(i==RoofBegin||(i<RoofBegin&&Pair.Key->IsCollisionEnabled())||FittingSlots.Contains(i))
            Pair.Key->UpdateInstanceTransform(Pair.Value,FTransform(FQuat::Identity,Center,V::ZeroVector),true,true,true);
    }
}

// Ground-floor damage leaves the equipment instanced. A roof impact
// or the loss of its supports is what calls for individual bodies.
void FSite::UnbatchRoof()
{
    RoofResolved=true;
    for(int i=HardwareBegin;i<RoofEnd;i++) {
        auto& Pair=Instances[i];
        Pair.Key->UpdateInstanceTransform(Pair.Value,FTransform(FQuat::Identity,Center,V::ZeroVector),true,true,true);
    }
}

bool FSite::Equipment(const FPart& Piece) const
{
    return Piece.Kind==FPart::Prop&&Piece.Center.Z>Center.Z+Size.Z;
}

// The site owns the stable index. The citywide instance number can
// change when a different block is populated first on reload.
bool FSite::RetireTrim(Batch* Concrete,Batch* Lenses,int32 Slot)
{
    if(Slot<RoofEnd||!Instances.IsValidIndex(Slot)||RetiredTrim.Contains(Slot)) return false;
    auto* Pool=Instances[Slot].Key;
    const bool Lens=Slot==StockLensSlot[0]||Slot==StockLensSlot[1];
    if(!Pool||(Lens?(!StockLight||Pool!=Lenses):Pool!=Concrete&&!DoorFitting(Slot)&&!WindowRails.Contains(Slot))) return false;
    if(!Pool->UpdateInstanceTransform(Instances[Slot].Value,
        FTransform(FQuat::Identity,Center,V::ZeroVector),true,true,true)) return false;
    if(Lens) {
        // Two banks share this one light. A second failure cannot
        // switch a dead circuit or either street light back on.
        const int32 OtherLens=StockLensSlot[Slot==StockLensSlot[0]?1:0];
        const bool Last=RetiredTrim.Contains(OtherLens);
        StockLight->SetIntensity(Last?0.f:.5f*StockLight->Intensity);
        if(Last) StockLight->SetVisibility(false);
        else if(Instances.IsValidIndex(OtherLens)&&Instances[OtherLens].Key==Lenses) {
            // Centre the shared source on the surviving panel. Its capsule
            // spans the diffuser and clears the glass by one centimetre.
            FTransform Panel;
            if(Lenses->GetInstanceTransform(Instances[OtherLens].Value,Panel,true)&&Panel.GetScale3D().GetMin()>.001) {
                const V Extent=Panel.GetScale3D()*50.;
                const V Below=Panel.GetLocation()-Panel.GetUnitAxis(EAxis::Z)*(Extent.Z+Extent.X+1.);
                StockLight->SetWorldLocationAndRotation(Below,FRotationMatrix::MakeFromZ(Panel.GetUnitAxis(EAxis::Y)).Rotator());
                StockLight->SetSourceRadius(float(Extent.X));
                StockLight->SetSourceLength(float(2.*(Extent.Y-Extent.X)));
            }
        }
    }
    RetiredTrim.Add(Slot);
    return true;
}

void FSite::ClearTrim(bool RoofOnly)
{
    for(int i=0;i<Instances.Num();i++) {
        if((i>=RoofBegin&&i<RoofEnd)!=RoofOnly) continue;
        auto& Pair=Instances[i];
        // All facade detail follows the bearing structure, including
        // solid rails and mullions. Never revive or remove a coarse body here.
        if(i>=RoofEnd||!Pair.Key->IsPhysicsCollisionEnabled())
            Pair.Key->UpdateInstanceTransform(Pair.Value,FTransform(FQuat::Identity,Center,V::ZeroVector),true,true,true);
    }
    if(RoofOnly) Roof.Reset();
}

// Until the top plate loses its bearing, the roof equipment remains bolted
// down. The load then inherits the linear and angular motion of the plate.
void FStreet::UnseatRoof(int Index,V Velocity,V Spin,const FPart* Struck,double StrikerKg,UPrimitiveComponent* Striker)
{
    auto& Site=Sites[Index];
    const FFractureBond FixtureBond(*this,Anchor);
    TArray<FPart> Release;
    if(!Site.RoofResolved) {
        Site.UnbatchRoof();
        Release=MoveTemp(Site.Roof);
    }
    TArray<UPrimitiveComponent*,TInlineAllocator<12>> Bolted;
    // The four coping runs are axis aligned in the street, but two
    // are quarter turns of the same long, narrow section.
    auto Bounds=[](const FPart& Piece) {
        const V Half=Piece.Size*.5;
        return FBox(-Half,Half).TransformBy(FTransform(Piece.Angle,Piece.Center));
    };
    const FBox Contact=Struck?Bounds(*Struck).ExpandBy(4.):FBox(ForceInit);
    for(auto& [M,Part]:Parts) {
        if(Part.Site!=Index||!Site.Equipment(Part)) continue;
        // A direct blow to the housing also frees its lid and door.
        // On loss of the deck all the remaining fixtures come down.
        if(Struck&&!Contact.Intersect(Bounds(Part))) continue;
        Bolted.Add(M);
    }
    for(auto* Body:Bolted) {
        Release.Add(Parts[Body]);
        Remove(Body);
    }
    if(!Struck) Site.ClearTrim(true);
    if(Release.IsEmpty()) return;
    TArray<FPart> Pieces;
    for(auto& Detail:Release) {
        Detail.Kind=FPart::Loose;
        if(Detail.Finish!=TEXT("cement")) {
            Pieces.Add(Detail);
            continue;
        }
        Detail.Outline={{0,0},{1,0},{1,1},{0,1}};
        // A solid coping separates at the joints between courses.
        // A hollow stair enclosure has four 28 cm walls instead.
        constexpr double Wall=28.;
        if(FMath::Min(Detail.Size.X,Detail.Size.Y)<=2.*Wall+1.) {
            const int Runs=FMath::CeilToInt(Detail.Size.Y/(6.*Detail.Size.X));
            Pieces.Append(Detail.Shear(Runs,Scatter));
            continue;
        }
        for(int Side=0;Side<4;Side++) {
            FPart Shell=Detail;
            Shell.Angle.Yaw+=90.*Side;
            Shell.Size.X=Wall;
            Shell.Size.Y=Side%2?Detail.Size.X-2.*Wall-1.:Detail.Size.Y;
            Shell.Center+=Shell.Angle.Vector()*((Side%2?Detail.Size.Y:Detail.Size.X)-Wall)*.5;
            Pieces.Append(Shell.Divide(2,2,Scatter));
        }
    }
    if(Struck&&StrikerKg>0.) {
        double Mass=0.;
        for(const auto& Piece:Pieces) Mass+=Piece.Kilograms();
        Velocity*=StrikerKg/(StrikerKg+Mass);
        // Chaos stopped the normal motion against a fixed base. After
        // bolt failure both bodies retain a common normal velocity.
        if(Striker) {
            Striker->AddImpulse(Velocity,NAME_None,true);
            UE_LOG(LogTemp,Display,TEXT("Fixture yield %.1f kg, striker %.1f kg, retained %s cm/s"),
                Mass,StrikerKg,*Velocity.ToCompactString());
        }
    }
    UE_LOG(LogTemp,Display,TEXT("Roof equipment unseated at site %d at %.3f"),Index,Time);
    const V Pivot=Site.Center+Up*Site.Size.Z;
    // Cook each run of cut coping or stairwell walls before registering
    // it. Interleaved flashings and other fittings keep their own slots.
    for(int First=0;First<Pieces.Num();) {
        int Stop=First+1;
        if(!Pieces[First].Outline.IsEmpty())
            while(Stop<Pieces.Num()&&!Pieces[Stop].Outline.IsEmpty()) ++Stop;
        const auto Faces=PrepareWalls(MakeArrayView(Pieces.GetData()+First,Stop-First));
        for(int i=First;i<Stop;++i) {
            const auto& Piece=Pieces[i];
            Add(Piece,Velocity+(Spin^(Piece.Center-Pivot)),Spin,nullptr,nullptr,Faces.IsEmpty()?nullptr:Faces[i-First]);
        }
        First=Stop;
    }
    FixtureBond.TransferRetired(*this,[&](const FPart& Piece) {
        return Piece.Site==Index&&Piece.Kind==FPart::Loose;
    });
}

void FStreet::LoseBearing(UPrimitiveComponent* M,TConstArrayView<V> Seats)
{
    auto& Part=Parts[M];
    Part.Kind=FPart::FallingSpan;
    Part.Wear=0;
    if(Part.Masonry()) M->SetPhysMaterialOverride(RubbleContact);
    Solid(M,true,Part.Kilograms());
    Part.ContactMass=M->GetMass();
    // The last pier or pair of piers carries the inner edge. Gravity
    // turns a released course about the closest point on its lower bed.
    // The bearing cannot pull it sideways if the last pier is gone.
    const V Mass=M->GetCenterOfMass();
    V Spin=V::ZeroVector,Velocity=V::ZeroVector;
    if(!Seats.IsEmpty()&&Tune.BearingSlip>0) {
        const V Bearing=Seats.Num()==1?Flat(Seats[0]):FMath::ClosestPointOnSegment(Flat(Mass),Flat(Seats[0]),Flat(Seats[1]));
        V Pivot=Bearing+Up*(Mass.Z-.5*Part.Size.Z);
        if(Part.HasWindows()) {
            // The edge may slope. Exclude the cut sides and upper bed.
            double Best=DBL_MAX;
            for(int i=0;i<Part.Outline.Num();i++) {
                const auto A=Part.Outline[i],B=Part.Outline[(i+1)%Part.Outline.Num()];
                if(A.Y>.45||B.Y>.45) continue;
                auto Toe=[&](FVector2D Q) {
                    return Part.Center+Part.Angle.RotateVector(V(-.5,Q.X-.5,Q.Y-.5)*Part.Size);
                };
                const V Start=Toe(A),End=Toe(B);
                const V At=FMath::ClosestPointOnSegment(Flat(Start),Flat(End),Bearing);
                const double D=V::DistSquared2D(At,Bearing);
                if(D>=Best) continue;
                Pivot=FMath::Lerp(Start,End,V::Dist2D(Start,At)/FMath::Max(.01,V::Dist2D(Start,End)));
                Best=D;
            }
        }
        // Parallel-axis theorem, using the solver's actual compound inertia.
        const V Arm=Mass-Pivot;
        const V Axis=Up^Dir(Arm);
        const double Radius2=Arm.SizeSquared()+(Axis|M->ScaleByMomentOfInertia(Axis))/Part.ContactMass;
        const double FreeSpeed=FMath::Sqrt(2.*Tune.Gravity*Tune.BearingSlip);
        Spin=Axis*(FreeSpeed*Arm.Size2D()/FMath::Max(1.,Radius2));
        Velocity=Spin^Arm;
    }
    M->SetPhysicsAngularVelocityInRadians(Spin);
    SetDebrisDrag(M,Part);
    M->SetPhysicsLinearVelocity(Velocity);
    if(Sites[Part.Site].IsRoof(Part)) UnseatRoof(Part.Site,Velocity,Spin);
}

void FStreet::FailureFront()
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_FailureFront);
    if(Failing.IsEmpty()) return;
    for(auto It=Failing.CreateIterator();It;++It) {
        const int SiteId=*It;
        const FSite& Building=Sites[SiteId];
        const V Base=Building.Center;
        TArray<V,TInlineAllocator<4>> Seats;
        TArray<UPrimitiveComponent*> Hanging;
        TArray<UPrimitiveComponent*> Transferring;
        V Tip=V::ZeroVector;
        double Lowest=DBL_MAX,LowestDeck=DBL_MAX;
        FBox BearingBounds(ForceInit);
        auto Storey=[&](const FPart& Piece) {
            if(Piece.HasWindows()) {
                const int Levels=FMath::RoundToInt((Building.Size.Z-410)/313.333333);
                return Levels-1-FMath::FloorToInt((Piece.UV.A+.5*Piece.UV.G)*Levels);
            }
            double Bottom=Piece.Center.Z-Base.Z-(!Piece.Deck()&&Piece.Size.Z>80?Piece.Size.Z*.5:0.);
            return FMath::RoundToInt((Bottom-410)/313.333333);
        };
        for(auto& [M,Part]:Parts) if(Part.Site==SiteId) {
            if(Part.Kind==FPart::Pier||Part.Kind==FPart::Retained||
               (Part.Kind==FPart::Post&&Part.Size.Z>Part.Size.X))
                BearingBounds+=M->Bounds.GetBox();
            if(Part.Kind==FPart::Pier) {Seats.Add(Part.Center);Tip-=Flat(Part.Center-Base);}
            if(Part.Kind==FPart::Hanging) {
                Hanging.Add(M);
                const double Level=Storey(Part);
                Lowest=FMath::Min(Lowest,Level);
                if(Part.Outline.IsEmpty()&&Part.Deck()) LowestDeck=FMath::Min(LowestDeck,Level);
            } else if(Part.Kind==FPart::FallingSpan) Transferring.Add(M);
        }
        if(Hanging.IsEmpty()) {It.RemoveCurrent();continue;}
        Tip=Tip.IsNearlyZero()?Dir(Player.Pos()-Base):Dir(Tip);
        // Fractured pieces no longer carry load. Unbroken pieces must slip
        // or rotate before the next level can follow them down.
        int BearingCount=0;
        for(auto* M:Transferring) {
            const FPart& Piece=Parts[M];
            if(!Piece.BearingKnown||Storey(Piece)!=Lowest-1||Piece.Size.Z<80||Piece.Deck()) continue;
            const V Gap=Piece.Center-M->GetComponentLocation();
            if(Gap.Z<42&&Gap.Size2D()<55&&M->GetPhysicsLinearVelocity().Z>-190&&Piece.Wear<.24) {
                BearingBounds+=M->Bounds.GetBox();
                BearingCount++;
            }
        }
        // As at the foundation, a full slab needs a reaction on
        // both sides of its centre. Even the combined outer bounds
        // of the surviving seats cannot bear a load beyond them.
        if(BearingCount>=3&&(LowestDeck!=Lowest||BearingBounds.IsInsideOrOnXY(Base))) continue;
        // Only the storey losing its support needs individual hulls.
        // A skew load opens the slimmest sections above and below a
        // window. Its glass cannot hold the separating head and sill.
        for(int k=Hanging.Num()-1;k>=0;k--) {
            const FPart& Course=Parts[Hanging[k]];
            if(Storey(Course)!=Lowest) continue;
            TArray<FPart> LostPanes;
            TArray<V> OpenBeds;
            auto Sections=Course.SplitBays(Tune,Tip,&LostPanes,Seats,&OpenBeds);
            if(Sections.IsEmpty()) continue;
            // The first grit comes off before the panel lands. Leave
            // the rest of the same fragment budget for the broken sash.
            const V Out=Course.Angle.Vector();
            const double SlipSpeed=FMath::Sqrt(2.*Tune.Gravity*Tune.BearingSlip);
            for(const V& Joint:OpenBeds) {
                if(Course.Spall()==ESpall::Brick) ShedBed(Joint,Course.Angle.Quaternion(),V::ZeroVector,SlipSpeed,1);
                else Eject(Joint,(Tip+Out-Up)*(.5*SlipSpeed),3,Course.Spall());
            }
            for(const auto& Pane:LostPanes)
                Eject(Pane.Center,Tip*127.+Out*83.-Up*51.,6,ESpall::Glass);
            Remove(Hanging[k]);
            Hanging.RemoveAtSwap(k);
            // Finish this row before releasing its bearings. Keep the
            // same actor and material order through registration.
            const auto BayFaces=PrepareWalls(Sections);
            for(int i=0;i<Sections.Num();++i)
                Hanging.Add(Add(Sections[i],V::ZeroVector,V::ZeroVector,nullptr,nullptr,BayFaces[i]));
        }
        // A fire escape remains at its windows until the anchors on
        // that level pull out. Do not release upper floors in advance.
        for(auto& [M,Fixture]:Parts) {
            if(Fixture.Site!=SiteId||Fixture.Kind!=FPart::Prop||!Fixture.FireEscape()) continue;
            const int Level=FMath::FloorToInt((Fixture.Center.Z-Base.Z-410.)/(940./3.));
            if(Level==Lowest) Unbolt(M,Fixture);
        }
        int Released=0;
        for(auto* M:Hanging) {
            auto& Piece=Parts[M];
            if(Storey(Piece)!=Lowest) continue;
            bool Attached=false;
            if(!Piece.Deck()&&Piece.Size.Z>80) {
                for(V Seat:Seats) if(V::Dist2D(Piece.Center,Seat)<405) {
                    // A pier only supports the wall if its upright still exists.
                    for(const auto& Pair:Parts) {
                        auto& Post=Pair.Value;
                        if(Post.Site==SiteId&&Post.Kind==FPart::Post&&Post.Size.Z>Post.Size.X&&
                            V::Dist2D(Post.Center,Seat)<40&&FMath::Abs(Piece.Center.Z-Post.Center.Z)<60) {Attached=true;break;}
                    }
                    if(Attached) break;
                }
            }
            if(Attached) {Piece.Kind=FPart::Retained;continue;}
            LoseBearing(M,Seats);Released++;
        }
        UE_LOG(LogTemp,Display,TEXT("Loss of bearing at site %d level %d freed %d members"),SiteId,int(Lowest),Released);
        Dirty=true;
    }
}

