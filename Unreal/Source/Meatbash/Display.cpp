#include "Simulation.h"
#include "FractureBond.h"
#include "Engine/OverlapResult.h"
#include "Async/ParallelFor.h"
#include "ConvexProfiles.h"
#include "ContactHull.h"
#include "Chaos/GJK.h"
#include "Chaos/CastingUtilities.h"
#include "Chaos/TriangleRegister.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Physics/GenericPhysicsInterface.h"
#include "PhysicsEngine/PhysicsSettings.h"
#include "Chaos/CollisionConvexMesh.h"
#include "Chaos/TriangleMeshImplicitObject.h"

namespace
{
bool FixedBed(const FStreet& Street,const FOverlapResult& Surface)
{
    auto* Piece=Surface.GetComponent();
    return Surface.bBlockingHit&&Street.IsPavement(Piece)&&Piece->IsPhysicsCollisionEnabled()&&!Piece->IsSimulatingPhysics();
}

// A slab can pin a rack into a sidewalk before its seams give way.
// Separate the actual back and tray shapes from each supporting body
// once, before the compound is replaced by independent pieces.
double RackLift(const FStreet& Street,UPrimitiveComponent* Cabinet)
{
    const FStreet::FCaseLayout Layout(Street.Parts.FindChecked(Cabinet).Size);
    const V Origin=Cabinet->GetComponentLocation();
    const FQuat Rotation=Cabinet->GetComponentQuat();
    const V TrayHalf=.5*Layout.TraySize();
    FBox Envelope(-.5*Layout.S,.5*Layout.S);
    Envelope+=Layout.Tray(0)-TrayHalf;
    Envelope+=Layout.Tray(Layout.Levels)+TrayHalf;
    if(Layout.Refrigerated()) Envelope+=Layout.Hood()+.5*Layout.HoodSize();
    TArray<FOverlapResult> Surfaces;
    FCollisionQueryParams Query;
    Query.AddIgnoredComponent(Cabinet);
    Street.World->OverlapMultiByChannel(Surfaces,Origin+Rotation.RotateVector(Envelope.GetCenter()),
        Rotation,ECC_Visibility,FCollisionShape::MakeBox(Envelope.GetExtent()),Query);
    const double Run=Envelope.GetSize().Size();
    double Lift=0.;
    for(const auto& Surface:Surfaces) {
        if(!FixedBed(Street,Surface)) continue;
        auto* Bed=Surface.GetComponent()->GetBodyInstance(NAME_None,true,Surface.GetItemIndex());
        if(!Bed) continue;
        auto Seat=[&](V At,V Half) {
            const V End=Origin+Rotation.RotateVector(At);
            FHitResult Contact;
            if(Bed->Sweep(Contact,End+Up*Run,End,Rotation,FCollisionShape::MakeBox(Half),false)&&
               !Contact.bStartPenetrating&&Contact.ImpactNormal.Z>.5)
                Lift=FMath::Max(Lift,Run*(1.-Contact.Time));
        };
        Seat(V::ZeroVector,.5*Layout.S);
        for(int i=0;i<=Layout.Levels;i++) Seat(Layout.Tray(i),TrayHalf);
        if(Layout.Refrigerated()) Seat(Layout.Hood(),Layout.HoodSize()*.5);
    }
    return Lift;
}

// The same pose seeds survive a save. Put the yaw on the rigid body
// at release so a rolling label cannot snap back to the aisle.
double ShelfAngle(const FStreet::FProduct& Item)
{
    const V At=Item.Center;
    const double Seed=FMath::Sin(At.Y*.794+At.X*.34+At.Z*1.47);
    return Item.Shape?Seed*(.45+1.94*Seed*Seed):Seed*.052;
}

}

// A batch owns its forms only until every body has been registered. No
// worker accesses a live component or the mutable contents of a cabinet.
struct FStreet::FStockForm {
    TArray<V> P,Normals;
    TArray<FVector2D> UV;
    TArray<int32> Faces;
    FKConvexElem Support;
    void Build(const TArray<FProduct>& Items,TArray<V>* Hull=nullptr,bool Crushed=false);
    // The stocked labels share one query-only section. Match the UE 5.9
    // cook's float positions, first-occurrence zero-distance weld, winding
    // and remaps. The triangle tree itself is still built by Chaos.
    Chaos::FTriangleMeshImplicitObjectPtr LensShape(Skin* SkinMesh) const {
        if(P.IsEmpty()||P.Num()>=TNumericLimits<uint16>::Max()||
           SkinMesh->bUseAsyncCooking||!SkinMesh->bUseComplexAsSimpleCollision||
           SkinMesh->bAlwaysCreatePhysicsState||UPhysicsSettings::Get()->bSupportUVFromHitResults)
            return {};
#if WITH_EDITOR
        if(SkinMesh->GetWorld()->bEnableTraceCollision) return {};
#endif
        const auto* Setup=SkinMesh->GetBodySetup();
        static auto* Clean=IConsoleManager::Get().FindConsoleVariable(TEXT("p.EnableMeshClean"));
        if(Setup->bNeverNeedsCookedCollisionData||!Clean||!Clean->GetInt()||Setup->bSupportUVsAndFaceRemap||!Setup->bSupportFaceRemapOnMeshBVH)
            return {};
        TMap<FVector3f,int32> Weld;
        TArray<FVector3f> Points;
        auto VertexMap=MakeUnique<TArray<int32>>();
        Weld.Reserve(P.Num()); Points.Reserve(P.Num()); VertexMap->Reserve(P.Num());
        for(const V& Position:P) {
            const FVector3f Point(Position);
            // Hash both signs of zero together and keep the first point verbatim.
            const FVector3f Key(Point.X==0.f?0.f:Point.X,Point.Y==0.f?0.f:Point.Y,Point.Z==0.f?0.f:Point.Z);
            const int32 Index=Weld.FindOrAdd(Key,Points.Num());
            if(Index==Points.Num()) Points.Add(Point);
            VertexMap->Add(Index);
        }
        TArray<Chaos::TVec3<uint16>> Triangles;
        auto FaceMap=MakeUnique<TArray<int32>>();
        Triangles.Reserve(Faces.Num()/3); FaceMap->Reserve(Faces.Num()/3);
        for(int i=0;i<Faces.Num();i+=3) {
            const int A=(*VertexMap)[Faces[i+1]],B=(*VertexMap)[Faces[i]],C=(*VertexMap)[Faces[i+2]];
            if(((Points[A]-Points[B])^(Points[A]-Points[C])).SizeSquared()<=UE_SMALL_NUMBER||
               !Chaos::FConvexBuilder::IsValidTriangle(Points[A],Points[B],Points[C])) return {};
            FaceMap->Add(i/3);
            Triangles.Emplace(uint16(A),uint16(B),uint16(C));
        }
        if(!Setup->bSupportVertexRemap||!Chaos::TriMeshPerPolySupport) VertexMap.Reset();
        TArray<uint16> SurfaceIds;
        SurfaceIds.Init(0,Triangles.Num());
        Chaos::FTriangleMeshImplicitObject::ParticlesType Vertices;
        Vertices.AddParticles(Points.Num());
        for(int i=0;i<Points.Num();++i) Vertices.SetX(i,Points[i]);
        Chaos::FTriangleMeshImplicitObjectPtr Shape(new Chaos::FTriangleMeshImplicitObject(
            MoveTemp(Vertices),MoveTemp(Triangles),MoveTemp(SurfaceIds),MoveTemp(FaceMap),MoveTemp(VertexMap),false));
        Shape->SetDoCollide(false);
        return Shape;
    }
    void Publish(Skin* SkinMesh,bool Shelf) const {
        if(P.IsEmpty()) SkinMesh->ClearAllMeshSections();
        else SkinMesh->CreateMeshSection(0,P,Faces,Normals,UV,{},{},Shelf);
    }
};

void FStreet::FStockForm::Build(const TArray<FProduct>& Items,TArray<V>* Hull,bool Crushed)
{
    for(const auto& Product:Items) {
        // A saved label is a stable pair of seeds. Both the stocked
        // mesh and the rolling can sample exactly the same wrapper.
        const int Style=Product.Shape;
        const int Variant=FMath::FloorToInt(FMath::Frac(Product.Label.Y*3.1)*4.);
        const int Type=Style*5+FMath::FloorToInt(FMath::Frac(Product.Label.X)*(Style==2?6.:5.));
        const int Tile=Variant*16+Type;
        const FVector2D Corner(Tile%8,Tile/8);
        auto Wrap=[&](double X,double Y) {
            return (Corner+FVector2D(.04+.92*X,.04+.92*Y))*.125;
        };
        const double Height=Product.Size.Z;
        const V Base=Product.Center-Up*Height*.5;
        const int Sides=Style==0?4:12;
        const double Turn=Hull?0.:ShelfAngle(Product);
        const int Short=FPart::FoldAxis(Product.Size);
        const double Phase=Product.Label.X*19.+Product.Label.Y*34.;
        // A rim shares the same rays at each height and on both
        // sides of a label seam, even after the wrapper buckles.
        V Rays[12];
        for(int j=0;j<Sides;j++) {
            const double Angle=Turn+(j+.5)*2*PI/Sides;
            Rays[j]=V(FMath::Cos(Angle),FMath::Sin(Angle),0);
        }
        auto Segment=[&](double A,double B,double Bottom,double Top) {
            // Centre each cap on the folded rim. Leaving its original
            // tip in place put it outside the new contact envelope.
            auto Cap=[&](V Normal) {
                Normals.Add(Normal);UV.Add(Wrap(.025,.01));
                return P.Add(V::ZeroVector);
            };
            const int Lid=B>=1.?Cap(Up):INDEX_NONE;
            const int Foot=A<=0.?Cap(-Up):INDEX_NONE;
            for(int j=0;j<Sides;j++) {
                const V L=Rays[j],R=Rays[(j+1)%Sides];
                if(Hull&&Style&&!Crushed) {
                    if(A==0.) Hull->Add(Base+L*Bottom);
                    if(B==1.||Top==Bottom) Hull->Add(Base+L*Top+Up*(Height*B));
                }
                V N=Dir(L+R);
                int First=P.Num();
                for(int s=0;s<4;s++) {
                    bool Upper=s>=2;
                    V Vertex=Base+(s%2?R:L)*(Upper?Top:Bottom)+Up*(Upper?B:A)*Height;
                    if(Crushed) {
                        // Fold the printed face along alternating buckles.
                        // Both sides of a seam evaluate the same crease.
                        const double T=Upper?B:A;
                        const V Edge=s%2?R:L;
                        V Point=Vertex-Product.Center;
                        Point.Y*=Product.Size.Y/Product.Size.X;
                        const double Ring=FMath::Sin(PI*T);
                        const double Twist=Edge.X*.73+Edge.Y*.39;
                        const double Ripple=FMath::Cos(T*PI*6.+Phase+Twist);
                        const double Dent=Ring*(.14+.12*Ripple);
                        Point.X*=1.-Dent*(Short==1?.44:1.);
                        Point.Y*=1.-Dent*(Short==0?.44:1.);
                        Point[Short]*=.83+.17*Ripple;
                        if(Short<2) Point[Short]+=Product.Size[Short]*.096*Ring*FMath::Sin(PI*3.*T+Phase);
                        else Point.Z+=Height*.056*FMath::Sin(Twist*4.+Phase)*Ring;
                        Vertex=Product.Center+Point;
                    }
                    P.Add(Vertex);
                    const V AxisNormal=Style?(s%2?R:L):N;
                    Normals.Add((AxisNormal+Up*((Bottom-Top)/((B-A)*Height))).GetSafeNormal());
                    const double U=Style?double((j+5)%Sides+s%2)/Sides:double(s%2);
                    // Successive rays walk to the reader's left on
                    // the outer face. Keep the seam at the same ray.
                    UV.Add(Wrap(1.-U,1.-(Upper?B:A)));
                }
                if(Crushed) {
                    const V Facet=((P[First+1]-P[First])^(P[First+2]-P[First])).GetSafeNormal(1.e-9,N);
                    for(int k=First;k<First+4;k++) Normals[k]=Facet;
                }
                Faces.Append({First,First+2,First+1,First+1,First+2,First+3});
                if(Lid>=0) {
                    P[Lid]+=P[First+2];
                    Faces.Append({Lid,First+3,First+2});
                }
                if(Foot>=0) {
                    P[Foot]+=P[First];
                    Faces.Append({Foot,First,First+1});
                }
            }
            if(Lid>=0) P[Lid]=Crushed?P[Lid]/Sides:Base+Up*Height;
            if(Foot>=0) P[Foot]=Crushed?P[Foot]/Sides:Base;
        };
        double Radius=Product.Size.X*(Style==0?.707:.5);
        if(Crushed) {
            auto Gauge=[&](double U) {
                return Radius*(Style==2?1.-.64*FMath::SmoothStep(.63,.82,U):1.);
            };
            for(int j=0;j<8;j++) {
                const double A=j/8.,B=(j+1)/8.;
                Segment(A,B,Gauge(A),Gauge(B));
            }
        } else if(Style==2) {
            Segment(0,.63,Radius,Radius);
            Segment(.63,.82,Radius,Radius*.36);
            Segment(.82,1,Radius*.36,Radius*.36);
        } else Segment(0,1,Radius,Radius);
    }
}

static void DrawProducts(Skin* SkinMesh,const TArray<FStreet::FProduct>& Items)
{
    FStreet::FStockForm Shelf;
    Shelf.Build(Items);
    // The lens can fit between two trays. Stop it on the remaining
    // labels and open the gap as each packet leaves the case.
    if(auto Shape=Shelf.LensShape(SkinMesh)) {
        // Publish the render section without a second triangle cook.
        // Restore its collision bit and finished tree before registration.
        SkinMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Shelf.Publish(SkinMesh,false);
        SkinMesh->GetProcMeshSection(0)->bEnableCollision=true;
        SkinMesh->GetBodySetup()->TriMeshGeometries.Add(MoveTemp(Shape));
        SkinMesh->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
        return;
    }
    SkinMesh->SetCollisionEnabled(Items.IsEmpty()?ECollisionEnabled::NoCollision:ECollisionEnabled::QueryOnly);
    Shelf.Publish(SkinMesh,true);
}

TSharedPtr<FStreet::FStockForm> FStreet::MakeStockForm(const FPart& Part)
{
    auto Form=MakeShared<FStockForm>();
    const int Style=FCString::Atoi(*Part.Finish.Right(1));
    auto& Hull=Form->Support;
    Form->Build({{V::ZeroVector,Part.Size,FVector2D(Part.UV.R,Part.UV.G),Style}},&Hull.VertexData,!Part.Packed());
    return Form;
}

// Once released, the labelled skin and rigid body share one transform.
// Use the actual can rim and bottle shoulder as rolling contacts.
Skin* FStreet::FitProduct(const FPart& Part,Skin* Existing,FStockForm* Form)
{
    auto* Goods=Existing?Existing:NewObject<Skin>(Pawn);
    if(!Existing) {
        Goods->SetMobility(EComponentMobility::Movable);
        Goods->SetWorldLocationAndRotation(Part.Center,Part.Angle);
        Goods->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Goods->bUseComplexAsSimpleCollision=false;
        Goods->SetMaterial(0,Surface(TEXT("Grocery")));
    }
    TSharedPtr<FStockForm> Single;
    if(!Form) {
        Single=MakeStockForm(Part);
        Form=Single.Get();
    }
    auto& Shapes=Goods->GetBodySetup()->AggGeom;
    Shapes.BoxElems.Reset();
    if(!Part.Packed()) {
        const FBox Bounds(Form->P);
        const V Extent=Bounds.GetSize();
        auto& Fold=Shapes.BoxElems.Emplace_GetRef(Extent.X,Extent.Y,Extent.Z);
        Fold.Center=Bounds.GetCenter();
    } else if(Form->Support.VertexData.IsEmpty()) {
        check(Part.Finish.EndsWith(TEXT("0")));
        Shapes.BoxElems.Emplace(Part.Size.X,Part.Size.Y,Part.Size.Z);
    }
    Form->Publish(Goods,false);
    if(!Form->Support.VertexData.IsEmpty()&&!Form->Support.GetChaosConvexMesh()) {
        // Individual products restored from a save use the same cook.
        FKConvexElem* Profile=&Form->Support;
        CookStreetProfiles(Pawn,MakeArrayView(&Profile,1));
    }
    if(auto SolidHull=Form->Support.GetChaosConvexMesh()) {
        // Section publication resets the component's convex array.
        // Copy the profile, then attach the shared immutable geometry.
        auto& FreshHull=Shapes.ConvexElems.Emplace_GetRef(Form->Support);
        FreshHull.SetConvexMeshObject(MoveTemp(SolidHull),
            FKConvexElem::EConvexDataUpdateMethod::UpdateConvexDataOnlyIfMissing);
    }
    return Goods;
}

double FPart::CrushWork(const FStreetTuning& Settings) const
{
    if(Finish==TEXT("compressor")) return Settings.CoilCrush;
    if(ShopSign()) return Settings.TubeCrush;
    return Finish.EndsWith(TEXT("0"))?Settings.CartonCrush:
        Finish.EndsWith(TEXT("1"))?Settings.CanCrush:Settings.BottleCrush;
}

void FStreet::CrushProduct(Skin* MeshBody,FPart& Part,V Normal,double Work,bool PressFold)
{
    const bool Tubes=Part.ShopSign(),Coil=Part.CrushableCoil();
    if(Coil) {
        if(Part.Kind!=FPart::Loose||MeshBody==Held||PressFold) return;
    } else if(Tubes) {
        if(Part.Kind!=FPart::Loose||MeshBody==Held||Part.Size.Y<=FSite::FSign::ShellWidth||PressFold) return;
    } else if(!Part.Product()||Part.Packed()==PressFold) return;
    if(Work<Part.CrushWork(Tune)) return;
    const V Local=MeshBody->GetComponentQuat().UnrotateVector(Normal).GetAbs();
    const int Axis=Coil?0:Tubes?1:PressFold?FPart::FoldAxis(Part.Size):Local.X>Local.Y?(Local.X>Local.Z?0:2):(Local.Y>Local.Z?1:2);
    const double Before=Part.Size[Axis];
    if(PressFold&&Before<=FPart::FoldLimit) return;
    FProfileMotion Motion(MeshBody);
    V& Spin=Motion.Spin;
    auto SpinWork=[&]() {
        auto* Rigid=MeshBody->GetBodyInstance();
        const V W=Rigid->GetMassSpaceToWorldSpace().InverseTransformVectorNoScale(Spin);
        return W|(Rigid->GetBodyInertiaTensor()*W);
    };
    // The first crease swaps a round support for a box. Even as the
    // package shortens, that can increase inertia about the crush axis.
    const bool Turning=!Spin.IsZero();
    const double Prior=Turning?SpinWork():0.;
    const auto CameraResponse=(Coil||Tubes)?MeshBody->GetCollisionResponseToChannel(ECC_Camera):ECR_Ignore;
    if(Coil) {
        Part.Size.X=FPart::CoilDepth;
        if(Anchor==MeshBody&&FMath::Abs(Hook.X)>.5*Part.Size.X) FFractureBond::Release(*this);
        DressFixture(MeshBody,Part,true);
    } else if(Tubes) {
        Part.Size.Y=FSite::FSign::ShellWidth;
        // The rails and cabinet survive on this same component. Only the
        // projecting tube faces disappear from the local contact hull.
        if(Anchor==MeshBody&&FMath::Abs(Hook.Y)>.5*Part.Size.Y) FFractureBond::Release(*this);
        SignMesh(Part,MeshBody);
    } else {
        const double Depth=Part.Finish.EndsWith(TEXT("0"))?.19:Part.Finish.EndsWith(TEXT("1"))?.31:.24;
        Part.Size[Axis]=PressFold?FPart::FoldLimit:FMath::Max(FPart::FoldLimit,Before*Depth);
        Part.Finish=TEXT("stockFold")+Part.Finish.Right(1);
        FitProduct(Part,MeshBody);
    }
    Solid(MeshBody,true,Part.ContactMass,CameraResponse);
    if(!Tubes&&!Coil) MeshBody->GetBodyInstance()->SetMaxDepenetrationVelocity(135.f);
    if(Turning) {
        const double After=SpinWork();
        if(After>Prior) Spin*=FMath::Sqrt(Prior/After);
    }
    Motion.Restore(MeshBody);
    Dirty=true;
    if(Coil) Sound(TEXT("buckle1"),MeshBody->GetComponentLocation());
    if(Tubes) {
        const V Offset=MeshBody->GetRightVector()*(.5*Before);
        for(double Side:{-1.,1.}) Eject(MeshBody->GetComponentLocation()+Side*Offset,Motion.Travel+Side*(Spin^Offset),12,ESpall::Glass);
        Sound(TEXT("shatter2"),MeshBody->GetComponentLocation(),.6f);
    }
    if(Stress||Review) UE_LOG(LogTemp,Display,TEXT("Package crushed %.3f %s work %.2f J width %.2f to %.2f mass %.2f"),
        Time,*Part.Finish,Work,Before,Part.Size[Axis],MeshBody->GetMass());
}

void FStreet::Dismantle(UPrimitiveComponent* Cabinet,const FHitResult& Hit,V Impulse,double WorkJ)
{
    // Do this first. Products subtract their own mass from the cabinet
    // and may reallocate the parts map.
    const double Lift=RackLift(*this,Cabinet);
    if(Stress&&Lift>.01&&FParse::Param(FCommandLine::Get(),TEXT("ShelfFooting")))
        UE_LOG(LogTemp,Display,TEXT("Shelf seat f=%d case=%u correction=%.3f"),Frame,Cabinet->GetUniqueID(),Lift);
    DropProducts(Cabinet,Hit.ImpactPoint,MAX_int32,Up*Lift);
    const FPart Case=Parts.FindChecked(Cabinet);
    const double Kg=Cabinet->GetMass();
    const V Origin=Cabinet->GetComponentLocation()+Up*Lift;
    const FQuat Rotation=Cabinet->GetComponentQuat();
    const FCaseLayout Layout(Case.Size);
    const V S=Layout.S;
    TArray<FPart> Plates;
    double Stock=0.;
    auto Sheet=[&](V At,FQuat Turn,double Gauge,double Width,double Height,const TCHAR* Finish) {
        FPart Plate;
        Plate.Site=Case.Site;
        Plate.Kind=FPart::Loose;
        Plate.Finish=Finish;
        Plate.Center=Origin+Rotation.RotateVector(At);
        Plate.Angle=(Rotation*Turn).Rotator();
        Plate.Size=V(Gauge,Width,Height);
        Plate.Outline={{0,0},{1,0},{1,1},{0,1}};
        Stock+=Width*Height;
        Plates.Add(MoveTemp(Plate));
    };
    constexpr double Fold=4.;
    const FQuat FlatSheet(V::RightVector,-.5*PI);
    // Folded back, two cheeks and the insulated top and bottom.
    // Keep an open cavity between the members when a shelf tears out.
    Sheet(V((Fold-S.X)*.5,0,0),FQuat::Identity,Fold,S.Y,S.Z,TEXT("enamel"));
    for(double Side:{-1.,1.})
        Sheet(V(Fold*.5,Side*(S.Y-Fold)*.5,0),FQuat(Up,Side*.5*PI),
              Fold,S.X-Fold,S.Z,TEXT("iron"));
    for(double Side:{-1.,1.})
        Sheet(V(Fold*.5,0,Side*(S.Z-Fold)*.5),FlatSheet,Fold,S.Y-2.*Fold,S.X-Fold,TEXT("enamel"));
    const V TraySize=Layout.TraySize();
    for(int i=0;i<=Layout.Levels;i++)
        Sheet(Layout.Tray(i),FlatSheet,TraySize.Z,TraySize.Y,TraySize.X,TEXT("iron"));
    if(Layout.Refrigerated()) {
        // The lip wraps the upper tray. Unfold it at the seam without
        // putting the released front plate inside the tray or cover.
        const V Hood=Layout.Hood(),Extent=Layout.HoodSize();
        Sheet(Hood+V(.5*(Extent.X-Fold),0.,0.),FQuat::Identity,Fold,Extent.Y,Extent.Z,TEXT("enamel"));
        Sheet(Hood+V(-.5*Fold,0.,.5*(Extent.Z-Fold)),FlatSheet,Fold,Extent.Y,Extent.X-Fold,TEXT("enamel"));
    }

    // A tear runs across the stock at the loaded edge. Fold depth is
    // for contact stability. Each panel receives its share by sheet area.
    TArray<FPart> Pieces;
    for(auto& Plate:Plates) {
        Plate.BulkDensity=Kg/(Stock*Plate.Size.X);
        const V Offset=Plate.Angle.UnrotateVector(Hit.ImpactPoint-Plate.Center);
        const double Gap=FMath::Abs(Offset.X)-.5*Plate.Size.X;
        if(Gap<21.&&Plate.Size.Y>132.&&FMath::Abs(Offset.Z)<Plate.Size.Z*.5+15.) {
            auto Split=Plate.Divide(2,1,Scatter,&Hit);
            if(Split.Num()>1) {Pieces.Append(MoveTemp(Split));continue;}
        }
        Pieces.Add(MoveTemp(Plate));
    }
    // Contacts have already changed the body's velocity in Chaos.
    // Only a manually applied blow supplies a new external impulse.
    const V Travel=Cabinet->GetPhysicsLinearVelocity()+Impulse/Kg;
    const V Turn=Cabinet->GetPhysicsAngularVelocityInRadians();
    const auto Motion=FPart::Release(Pieces,Hit.ImpactPoint,Hit.ImpactNormal,FMath::Sqrt(20000.*WorkJ/Kg),Travel,Turn);
    const bool Rebounding=ReleaseView.Piece.Get()==Cabinet&&ReleaseView.Rebound(Time)>0.;
    Remove(Cabinet);
    double Released=0.;
    double Closest=DBL_MAX;
    TArray<UPrimitiveComponent*,TInlineAllocator<16>> Sheets;
    for(int i=0;i<Pieces.Num();++i) {
        auto* Panel=Add(Pieces[i],Motion[i].Velocity,Motion[i].Spin);
        Sheets.Add(Panel);
        Released+=Panel->GetMass();
        if(!Rebounding) continue;
        // Match the struck material on the clipped plates. The rack
        // may have been seated above the road before the pieces formed.
        const V Stop=ReleaseView.Contact+Up*Lift;
        const double Gap=V::DistSquared(Stop,Pieces[i].ClosestOnPrism(Stop));
        if(Gap<Closest) { Closest=Gap; ReleaseView.TornPanel=Panel; }
    }
    // Each shelf starts its first swept contact at its own torn pose.
    CaptureRelease(Sheets);
    Sound(TEXT("buckle1"),Hit.ImpactPoint);
    if(Review||Stress) UE_LOG(LogTemp,Display,TEXT("Cabinet split %.2f into %d panels, %.3f kg to %.3f kg"),
        Time,Pieces.Num(),Kg,Released);
}

void FStreet::FitDisplay(UPrimitiveComponent* Cabinet,const FPart& Part,const FDisplay* Saved)
{
    const V S=Part.Size;
    auto Attach=[&](V At,V Extent,const FString& Name) {
        auto* M=Shape(TEXT("Cube"),Name,Part.Center+Part.Angle.RotateVector(At),Extent,Part.Angle);
        M->AttachToComponent(Cabinet,FAttachmentTransformRules::KeepWorldTransform);
        return M;
    };
    const FCaseLayout Layout(S);
    const double Step=Layout.Step;
    auto& Stock=Displays.Add(Cabinet);
    if(Saved) {Stock=*Saved;Stock.OpenRows.Empty();}
    else if(Part.Kind==FPart::Loose) Stock.Mass=152.f; // Older saves had already dropped every product.
    Stock.MeshBody=Component<Skin>();
    Stock.MeshBody->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Stock.MeshBody->BodyInstance.bAutoWeld=false;
    Stock.MeshBody->SetGenerateOverlapEvents(false);
    Stock.MeshBody->SetCollisionResponseToAllChannels(ECR_Ignore);
    Stock.MeshBody->SetCollisionResponseToChannel(ECC_Camera,ECR_Block);
    Stock.MeshBody->SetWorldLocationAndRotation(Part.Center,Part.Angle);
    Stock.MeshBody->AttachToComponent(Cabinet,FAttachmentTransformRules::KeepWorldTransform);
    Stock.MeshBody->SetMaterial(0,Surface(TEXT("Grocery")));
    FRandomStream Packing(GetTypeHash(Part.Center));
    for(int i=0;i<Layout.Levels;i++) {
        const double H=Layout.Height(i);
        double Y=-S.Y*.5+4;
        while(!Saved&&Part.Kind==FPart::Prop&&Y<S.Y*.5-19) {
            // Products are packed by line. Leave occasional gaps rather
            // than alternating identical rows in every cooler.
            int Style=Packing.RandRange(0,2);
            double W=Style==0?Packing.FRandRange(13.,S.Z>230.?18.5:21.):Packing.FRandRange(9,14);
            double Height=Step*Packing.FRandRange(Style==1?.36:.57,Style==1?.53:.87);
            FVector2D Label(Packing.FRandRange(.01,.94),Packing.FRandRange(.48,.79));
            const int Line=Packing.RandRange(2,6);
            const double Width=W*(Style==0?1.052:1.);
            const double HalfRoom=(S.Z>230.?19.5:24.)-Width;
            const double Setback=Packing.FRand();
            const double Empty=Packing.FRand()<.24?.37:.062;
            for(int j=0;j<Line&&Y+Width<S.Y*.5-1;j++) {
                // Some rows have been pulled forward. Leave the last
                // few cans at the back and keep cartons inside the rail.
                const double Reach=FMath::Clamp(Setback+Packing.FRandRange(-.35,.35),0.,1.);
                const double Depth=Width*.5+FMath::Max(0.,HalfRoom)*Reach;
                V Center(S.X*.5+.5+Depth,Y+Width*.5,H+Height*.5);
                if(Packing.FRand()>Empty) Stock.Items.Add({Center,V(W,W,Height),Label,Style});
                Y+=Width+Packing.FRandRange(.12,1.94);
            }
            Y+=Packing.FRandRange(1.,6.);
        }
        const V TraySize=Layout.TraySize();
        const TCHAR* Trim=Layout.Refrigerated()?(i%2?TEXT("yellow"):TEXT("stripe")):TEXT("enamel");
        Attach(Layout.Tray(i)+V(.5*TraySize.X,0.,0.),V(1,S.Y,TraySize.Z),Trim);
    }
    DrawProducts(Stock.MeshBody,Stock.Items);
    for(double Side:{-1.,1.}) Attach(V(-S.X*.5-1,Side*(S.Y*.5-3),0),V(4,5,S.Z),TEXT("iron"));
    Attach(V(-S.X*.5-1.,0,-S.Z*.37),V(3,S.Y-4,9),TEXT("enamel"));
    if(Layout.Refrigerated()) {
        const TCHAR* Tube=Part.Kind==FPart::Prop?TEXT("lamp"):TEXT("streetLensOff");
        Stock.Tubes.Add(Attach(V(S.X*.5+24,0,S.Z*.5-3),V(6,S.Y-9,3),Tube));
        Attach(V(S.X*.5+29,0,S.Z*.5+11),V(3,S.Y-9,4),TEXT("stripe"));
        for(int i=-2;i<=2;i++) {
            double Y=i*(S.Y-4)/4;
            Attach(V(S.X*.5+23,Y,0),V(7,4,S.Z),TEXT("iron"));
            Stock.Tubes.Add(Attach(V(S.X*.5+26,Y,0),V(3,2,S.Z-6),Tube));
        }
    }
}


void FStreet::DropProducts(UPrimitiveComponent* Cabinet,TOptional<V> At,int Count,V Shift)
{
    auto& Stock=Displays.FindChecked(Cabinet);
    if(Stock.Items.IsEmpty()) return;
    const V Origin=Cabinet->GetComponentLocation()+Shift;
    const Rot Facing=Cabinet->GetComponentRotation();
    V Local;
    if(At.IsSet()) Local=Facing.UnrotateVector(*At-Origin);
    else {
        // Gravity selects an open edge, without an impact at that edge.
        const V Size=Parts.FindChecked(Cabinet).Size;
        const V Gravity=Cabinet->GetComponentQuat().UnrotateVector(-Up);
        Local=V(Size.X*.5,Gravity.Y*Size.Y*.5,Size.Z*.46);
    }
    const int Site=Parts.FindChecked(Cabinet).Site;
    static const bool AuditShelf=FParse::Param(FCommandLine::Get(),TEXT("ShelfFooting"));
    const double OriginalMass=Stock.Mass;
    const int Selected=FMath::Min(Count,Stock.Items.Num());
    // Ordered removal leaves all pinched goods at the end. Sort only
    // the untried trays as the rack rolls. A larger spill can retry
    // pins in the remaining slots. A blow starts at its own contact.
    const int Skip=At.IsSet()?0:FMath::Min(Stock.Pinched,Stock.Items.Num()-Selected);
    MakeArrayView(Stock.Items).Left(Stock.Items.Num()-Skip).Sort([Local](const FProduct& A,const FProduct& B) {
        return V::DistSquared(A.Center,Local)>V::DistSquared(B.Center,Local);
    });
    V RelativeMomentum=V::ZeroVector;
    double RemainingMass=OriginalMass;
    const V Drift=Cabinet->GetPhysicsLinearVelocity();
    const V Angular=Cabinet->GetPhysicsAngularVelocityInRadians();
    const V CentreOfMass=Cabinet->GetCenterOfMass()+Shift;
    // Account for rotation in the frame translating with the loaded
    // shelf. Use each installed principal basis, including the bottle.
    auto SpinMoment=[](UPrimitiveComponent* Item,V Rate) {
        const auto* Rigid=Item->GetBodyInstance();
        const auto Basis=Rigid->GetMassSpaceToWorldSpace();
        return Basis.TransformVectorNoScale(Basis.InverseTransformVectorNoScale(Rate)*Rigid->GetBodyInertiaTensor());
    };
    V Retained=SpinMoment(Cabinet,Angular),CarriedMomentum=V::ZeroVector,ReactionSpin=V::ZeroVector;
    double TurnBudget=Angular|Retained;
    const double ReleaseBegin=Stress?FPlatformTime::Seconds():0.;
    TArray<FPart> Packets;
    Packets.Reserve(Selected);
    TArray<int,TInlineAllocator<24>> Leads,Lines;
    for(int i=0;i<Selected;i++) {
        const auto& Item=Stock.Items.Last(Skip+i);
        FPart& Packet=Packets.AddDefaulted_GetRef();
        Packet.Kind=FPart::Loose;
        Packet.Finish=FString::Printf(TEXT("stock%d"),Item.Shape);
        Packet.UV=FLinearColor(Item.Label.X,Item.Label.Y,1,1);
        Packet.Site=Site;
        Packet.Size=Item.Size*.97;
        Packet.Center=Origin+Facing.RotateVector(Item.Center);
        Packet.Angle=(Facing.Quaternion()*FQuat(Up,ShelfAngle(Item))).Rotator();
        const int Match=Leads.IndexOfByPredicate([&](int Lead) {
            return Item.SameRow(Stock.Items.Last(Skip+Lead));
        });
        Lines.Add(Match==INDEX_NONE?Leads.Add(i):Match);
    }
    TArray<TSharedPtr<FStockForm>,TInlineAllocator<24>> Forms;
    Forms.SetNum(Leads.Num());
    // One product line can leave in several spills. Share the same
    // immutable wrapper and hull as within a spill, including when a
    // blocked packet retries. Every body still gets its own setup.
    TArray<int,TInlineAllocator<24>> Unopened;
    for(int k=0;k<Leads.Num();++k) {
        const auto& Item=Stock.Items.Last(Skip+Leads[k]);
        const auto* Row=Stock.OpenRows.FindByPredicate([&](const auto& Entry){return Entry.Key.SameRow(Item);});
        if(Row) Forms[k]=Row->Value;
        else Unopened.Add(k);
    }
    if(!Unopened.IsEmpty()) {
        ParallelFor(TEXT("StockForms"),Unopened.Num(),3,[&](int n) {
            const int k=Unopened[n];
            Forms[k]=MakeStockForm(Packets[Leads[k]]);
        });
        TArray<FKConvexElem*,TInlineAllocator<24>> Profiles;
        for(int k:Unopened) if(!Forms[k]->Support.VertexData.IsEmpty())
            Profiles.Add(&Forms[k]->Support);
        CookStreetProfiles(Pawn,Profiles);
        if(Count!=MAX_int32) for(int k:Unopened)
            Stock.OpenRows.Emplace(Stock.Items.Last(Skip+Leads[k]),Forms[k]);
    }
    const double Prepared=Stress?FPlatformTime::Seconds():0.;
    // A packet from an earlier spill can roll back into a loaded row.
    // Keep a pinched item and its mass on the tray until the space
    // clears or Dismantle releases the entire rack together.
    FCollisionQueryParams SpillQuery;
    SpillQuery.AddIgnoredComponent(Cabinet);
    TArray<FOverlapResult> Surfaces;
    auto LeaveTray=[&](FPart& Packet,const FStockForm& Form) {
        const FQuat Angle=Packet.Angle.Quaternion();
        auto ReleaseHull=[&](const auto& Hull) {
            auto Occupied=[&](V AtSeat) {
                Surfaces.Reset();
                FPhysicsInterface::GeomOverlapMulti(World,Hull,AtSeat,Angle,Surfaces,ECC_Visibility,SpillQuery,
                    FCollisionResponseParams::DefaultResponseParam,FCollisionObjectQueryParams::DefaultObjectQueryParam);
                return Surfaces.ContainsByPredicate([](const FOverlapResult& Hit) {
                    auto* Obstacle=Hit.GetComponent();
                    return Hit.bBlockingHit&&Obstacle&&Obstacle->IsPhysicsCollisionEnabled();
                });
            };
            if(!Occupied(Packet.Center)) return true;
            if(Count!=MAX_int32) return false;
            // The tray tears off now. Find the first clear seat towards
            // its open edge, without crossing another solid on the way.
            const V Out=Facing.Vector();
            double Room=FCaseLayout(Parts.FindChecked(Cabinet).Size).TraySize().X;
            constexpr double SkinGap=.01;
            TArray<FHitResult> Lane;
            FPhysicsInterface::GeomSweepMulti(World,Hull,Angle,Lane,Packet.Center,Packet.Center+Out*Room,
                ECC_Visibility,SpillQuery,FCollisionResponseParams(ECR_Overlap));
            for(const auto& Stop:Lane) if(!Stop.bStartPenetrating&&Stop.GetComponent()&&
                Stop.GetComponent()->IsPhysicsCollisionEnabled()&&Stop.GetComponent()->GetCollisionResponseToChannel(ECC_Visibility)==ECR_Block)
                Room=FMath::Min(Room,Stop.Distance-SkinGap);
            FHitResult Pin;
            if(Room>SkinGap&&FPhysicsInterface::GeomSweepSingle(World,Hull,Angle,Pin,Packet.Center+Out*Room,Packet.Center,
                ECC_Visibility,SpillQuery,FCollisionResponseParams::DefaultResponseParam)&&Pin.IsValidBlockingHit()) {
                const V Clear=Pin.Location+Out*FMath::Min(SkinGap,double(Pin.Distance));
                if(!Occupied(Clear)) Packet.Center=Clear;
            }
            // A sealed slot leaves the original contact for Chaos to
            // solve. The product and its mass must still leave the case.
            return true;
        };
        if(const auto& Profile=Form.Support.GetChaosConvexMesh())
            return ReleaseHull(FPhysicsInterface::GetGeometryCollection(*Profile));
        return ReleaseHull(FCollisionShape::MakeBox(.5*Packet.Size));
    };
    // Keep body creation, random impulses and mass transfer in the
    // order that the labels left the shelf, irrespective of cook order.
    const int Nearest=Stock.Items.Num()-1-Skip;
    int Dropped=0,Matched=0;
    for(int i=0;i<Selected;i++) {
        auto& Packet=Packets[i];
        if(!LeaveTray(Packet,*Forms[Lines[i]])) continue;
        const int Index=Nearest-i;
        const auto Item=Stock.Items[Index];
        Stock.Items.RemoveAt(Index,1,EAllowShrinking::No);
        ++Dropped;
        Matched+=Leads[Lines[i]]!=i;
        auto* Form=Forms[Lines[i]].Get();
        V Extra,Carried,Turn=Angular;
        if(At.IsSet()) {
            const double Near=FMath::Clamp(1.-V::Dist(Item.Center,Local)/155.,0.,1.);
            Carried=(Angular^(Packet.Center-CentreOfMass))*.74;
            Extra=Carried+Facing.Vector()*(23.+Near*109.)+Scatter.VRand()*31.;
            Turn+=Scatter.VRand()*(3.+Near*5.);
        } else {
            // At loss of support the product still moves with the tray.
            // A bottle's shoulder shifts its mass below the label centre.
            V Seat=Packet.Center;
            if(const auto& Hull=Form->Support.GetChaosConvexMesh())
                Seat+=Packet.Angle.RotateVector(Hull->GetCenterOfMass());
            Extra=Carried=Angular^(Seat-CentreOfMass);
        }
        auto* Product=Add(MoveTemp(Packet),Drift+Extra,Turn,nullptr,Form);
        const double Kg=Product->GetMass();
        const V Lever=Product->GetCenterOfMass()-CentreOfMass;
        const V Spin=SpinMoment(Product,Angular);
        Retained-=Spin+(Lever^(Carried*Kg));
        CarriedMomentum+=Carried*Kg;
        TurnBudget-=(Angular|Spin)+Kg*Carried.SizeSquared();
        if(At.IsSet()) ReactionSpin-=SpinMoment(Product,Turn-Angular)+(Lever^((Extra-Carried)*Kg));
        if(Stress&&AuditShelf) {
            // The pavement's unbroken top lies at world Z=0. Project
            // the actual label vertices rather than its rotated AABB.
            const auto* Wrapper=CastChecked<Skin>(Product)->GetProcMeshSection(0);
            const auto& Pose=Product->GetComponentTransform();
            double Low=DBL_MAX;
            for(const auto& Vertex:Wrapper->ProcVertexBuffer)
                Low=FMath::Min(Low,Pose.TransformPosition(Vertex.Position).Z);
            UE_LOG(LogTemp,Display,TEXT("Shelf birth f=%d id=%u case=%u style=%d low=%.3f z=%.3f vz=%.3f"),
                Frame,Product->GetUniqueID(),Cabinet->GetUniqueID(),Item.Shape,Low,Pose.GetLocation().Z,
                Product->GetPhysicsLinearVelocity().Z);
        }
        RemainingMass-=Kg;
        RelativeMomentum+=Extra*Kg;
    }
    if(Stress) UE_LOG(LogTemp,Display,TEXT("Shelf release %d products %d matched %d elapsed %.3f ms prep %.3f ms"),
        Frame,Dropped,Matched,(FPlatformTime::Seconds()-ReleaseBegin)*1000.,(Prepared-ReleaseBegin)*1000.);
    Stock.Pinched=!At.IsSet()&&Selected<=Nearest?Skip+Selected-Dropped:0;
    if(!Dropped) return;
    if(Stock.Items.IsEmpty()) Stock.OpenRows.Empty();
    Stock.Mass=static_cast<float>(RemainingMass);
    check(Stock.Mass>0);
    Parts.FindChecked(Cabinet).ContactMass=Stock.Mass;
    Cabinet->SetMassOverrideInKg(NAME_None,Stock.Mass,true);
    // Dismantle reads the velocity and removes this body in the same
    // step. A queued impulse would never reach the released panels.
    Cabinet->SetPhysicsLinearVelocity((Drift*RemainingMass-RelativeMomentum)/Stock.Mass);
    // Removing mass scales the whole case tensor, even for stock close
    // to the axis. Keep the passive transfer within its original energy
    // before applying the opposite torque of an actual jolt.
    const auto* Rigid=Cabinet->GetBodyInstance();
    const auto Basis=Rigid->GetMassSpaceToWorldSpace();
    const V Inertia=Rigid->GetBodyInertiaTensor();
    if(Inertia.GetMin()>0.&&(!Angular.IsZero()||!ReactionSpin.IsZero())) {
        const V LocalSpin=Basis.InverseTransformVectorNoScale(Retained);
        TurnBudget=FMath::Max(0.,TurnBudget-CarriedMomentum.SizeSquared()/Stock.Mass);
        const double Demand=LocalSpin|(LocalSpin/Inertia);
        const double Share=Demand>TurnBudget?FMath::Sqrt(TurnBudget/Demand):1.;
        const V TurnMoment=LocalSpin*Share+Basis.InverseTransformVectorNoScale(ReactionSpin);
        Cabinet->SetPhysicsAngularVelocityInRadians(Basis.TransformVectorNoScale(TurnMoment/Inertia));
    }
    DrawProducts(Stock.MeshBody,Stock.Items);
    Dirty=true;
    UE_LOG(LogTemp,Display,TEXT("Display at site %d shed %d products, %.2f kg. %d still on shelves"),Site,Dropped,OriginalMass-Stock.Mass,Stock.Items.Num());
}

// The last closed hand is supported by the actual moving grip. Before
// advancing the load, a loose packet can reach that skin without ever
// touching its rigid backing. Spend the free gap once across the step.
void BraceGoods(FStreet& Rig,float Dt)
{
    auto* Support=Rig.Held;
    const auto& G=Rig.Player;
    if(!Support||!G.Flexor.GripEnds||!G.Tendon||Dt<=0.f||!Support->IsSimulatingPhysics()) return;
    const auto* Pads=G.Tendon->GetProcMeshSection(2);
    if(!Pads||!Pads->bSectionVisible||Pads->ProcVertexBuffer.IsEmpty()) return;
    const auto& Hand=G.Tendon->GetComponentTransform();
    const FBox Palm=Pads->SectionLocalBox.TransformBy(Hand);
    FCollisionQueryParams Touch;
    Touch.AddIgnoredComponent(G.Body);
    Touch.AddIgnoredComponent(Support);
    TArray<FOverlapResult> Hits;
    Rig.World->OverlapMultiByChannel(Hits,Palm.GetCenter(),FQuat::Identity,ECC_Visibility,
        FCollisionShape::MakeBox(Palm.GetExtent()+V(.23*G.Radius())),Touch);
    TArray<UPrimitiveComponent*,TInlineAllocator<4>> Goods;
    for(const auto& Hit:Hits) {
        auto* Object=Hit.GetComponent();
        const auto* Part=Rig.Parts.Find(Object);
        if(Hit.bBlockingHit&&Object&&Object->IsPhysicsCollisionEnabled()&&Part&&Part->Packed()&&
           Part->CanNudge(Object,G.PhysicalMass()))
            Goods.AddUnique(Object);
    }
    struct FMotion {
        V Centre,Drift,Spin;
        explicit FMotion(UPrimitiveComponent* Piece) {
            const auto& Actor=Piece->BodyInstance.GetPhysicsActor()->GetGameThreadAPI();
            Centre=Piece->GetCenterOfMass();
            Drift=Piece->GetPhysicsLinearVelocity()+V(Actor.LinearImpulseVelocity());
            Spin=Piece->GetPhysicsAngularVelocityInRadians()+V(Actor.AngularImpulseVelocity());
        }
        V At(V P) const {return Drift+(Spin^(P-Centre));}
    };
    TArray<V> SkinSites;
    for(auto* Packet:Goods) {
        const FMotion Grip(Support),Loose(Packet);
        double Closing=0.,First=1.;
        V At=V::ZeroVector,Normal=V::ZeroVector;
        // A carton corner can enter between the digits before either
        // endpoint touches. Sweep the actual triangles against each cooked
        // convex in the packet frame. A single constraint accounts for
        // the first closing contact across all five fingers.
        VisitContactHulls(Packet->BodyInstance,[&](const auto& Hull,const FTransform& Frame,const FBox& Bounds) {
            const V Drift=Frame.InverseTransformVectorNoScale((Grip.At(Frame.GetLocation())-Loose.At(Frame.GetLocation()))*Dt);
            const V Turn=Frame.InverseTransformVectorNoScale((Grip.Spin-Loose.Spin)*Dt);
            if(Turn.IsZero()&&Drift.Size()<=.0001) return;
            SkinSites.Reset(Pads->ProcVertexBuffer.Num());
            for(const auto& Vertex:Pads->ProcVertexBuffer)
                SkinSites.Add(Frame.InverseTransformPosition(Hand.TransformPosition(Vertex.Position)));
            auto Corner=[](V P) {return MakeVectorRegister(float(P.X),float(P.Y),float(P.Z),0.f);};
            Chaos::Utilities::CastHelperNoUnwrap(Hull,Chaos::FRigidTransform3::Identity,[&](const auto& SolidBody,const auto& Relative) {
                const auto& Faces=Pads->ProcIndexBuffer;
                for(int i=0;i+2<Faces.Num();i+=3) {
                    const V A=SkinSites[Faces[i]],B=SkinSites[Faces[i+1]],C=SkinSites[Faces[i+2]];
                    const V P=(A+B+C)/3.;
                    const V Travel=Drift+(Turn^P);
                    const V Low=A.ComponentMin(B).ComponentMin(C),High=A.ComponentMax(B).ComponentMax(C);
                    if(!Bounds.Intersect(FBox(Low+Travel.ComponentMin(V::ZeroVector),High+Travel.ComponentMax(V::ZeroVector)))) continue;
                    if(((B-A)^(C-A)).SizeSquared()<1.e-16) continue;
                    const double Length=Travel.Size();
                    if(Length<=.0001) continue;
                    const Chaos::FTriangleRegister Patch(Corner(A),Corner(B),Corner(C));
                    Chaos::FReal Entry;
                    Chaos::FVec3 Local,Axis;
                    if(!Chaos::GJKRaycast2(SolidBody,Patch,Relative,Chaos::FVec3(Travel/Length),Length,Entry,Local,Axis,0.,true)) continue;
                    const V N=Frame.TransformVectorNoScale(Axis),Point=Frame.TransformPosition(Local);
                    // The centroid locates the contact. Only the approaching
                    // point's own speed can spend the remaining normal gap.
                    const double Gap=FMath::Max(.0,-(Travel|V(Axis))*FMath::Max(.0,Entry)/Length);
                    const double Speed=(Loose.At(Point)-Grip.At(Point))|N;
                    const double Rate=Speed-Gap/Dt;
                    if(Rate<=0.) continue;
                    const double Fraction=Gap/(Speed*Dt);
                    if(Fraction>First||(Fraction==First&&Rate<=Closing)) continue;
                    // A spinning packet can brush past the crease while the
                    // translated patch reaches it. Reject if a plane separates
                    // the entire arc, allowing for the bend of both chords.
                    if(Gap>0.&&!Turn.IsNearlyZero()) {
                        const V Mid=Bounds.GetCenter(),Half=Bounds.GetExtent();
                        auto MaxBox=[&](V K) {return (Mid|K)+(Half|K.GetAbs());};
                        auto MinPad=[&](V K) {return FMath::Min3(A|K,B|K,C|K);};
                        const V Pivot=Frame.InverseTransformPosition(Grip.Centre);
                        const double Arm=FMath::Sqrt(FMath::Max3(V::DistSquared(Pivot,A),V::DistSquared(Pivot,B),V::DistSquared(Pivot,C)));
                        const double BodyArm=Half.Size()+V::Dist(Mid,Frame.InverseTransformPosition(Loose.Centre));
                        const double Sag=(Grip.Spin.SizeSquared()*Arm+Loose.Spin.SizeSquared()*BodyArm)*(Dt*Dt*.125);
                        if(MinPad(Axis)-MaxBox(Axis)>Sag) {
                            const FQuat HandTurn=FQuat::MakeFromRotationVector(Grip.Spin*Dt);
                            const FQuat BoxTurn=FQuat::MakeFromRotationVector(Loose.Spin*Dt);
                            const V HandAxis=Frame.InverseTransformVectorNoScale(HandTurn.UnrotateVector(N));
                            const V BoxAxis=Frame.InverseTransformVectorNoScale(BoxTurn.UnrotateVector(N));
                            const V Origin=Frame.GetLocation();
                            const V Offset=Grip.Centre-Loose.Centre+(Grip.Drift-Loose.Drift)*Dt+
                                HandTurn.RotateVector(Origin-Grip.Centre)-BoxTurn.RotateVector(Origin-Loose.Centre);
                            if((Offset|N)+MinPad(HandAxis)-MaxBox(BoxAxis)>Sag) continue;
                        }
                    }
                    First=Fraction;Closing=Rate;At=Point;Normal=N;
                }
            });
        });
        if(Closing<=0.) continue;
        // One normal constraint across all pads and hulls. Put both
        // impulses at the same point to conserve angular momentum.
        const double A=FStreet::PointMass(Packet->BodyInstance,At,Normal);
        const double B=FStreet::PointMass(Support->BodyInstance,At,Normal);
        const V Impulse=Normal*(Closing*A*B/(A+B));
        Packet->AddImpulseAtLocation(-Impulse,At);
        Support->AddImpulseAtLocation(Impulse,At);
    }
}

void FStreet::ShiftStock(float Dt)
{
    for(auto& [Cabinet,Stock]:Displays) {
        // Apply the strongest jolt once per solver frame. The item
        // nearest the actual contact leaves first, even on a level rack.
        const int Shaken=FDisplay::ShockCount(Stock.Shock,Tune.ShelfShock);
        Stock.Shock=0.;
        if(Stock.Items.IsEmpty()||!Cabinet->IsSimulatingPhysics()) {Stock.Pinched=0;continue;}
        if(Shaken) DropProducts(Cabinet,Stock.Contact,Shaken);
        // A sleeping frame does not mean the load is supported. A
        // separate blocker can leave the tilted tray without waking it.
        if(Stock.Items.IsEmpty()) {Stock.Pinched=0;continue;}
        const V Gravity=Cabinet->GetComponentQuat().UnrotateVector(-Up);
        const double Spin=Cabinet->GetPhysicsAngularVelocityInRadians().Size();
        // The tall back arrests inward roll. The open face and the
        // ends spill first. Once inverted, no shelf can hold an item.
        const double Slip=FMath::Max3(Gravity.X,FMath::Abs(Gravity.Y),Gravity.Z);
        const double Unstable=FMath::Max(Slip-.23,(Spin-1.11)*.27);
        if(Unstable<=0) {Stock.Pinched=0;continue;}
        Stock.Release+=Dt*FMath::Clamp(Unstable*156.,0.,119.);
        const int Loose=FMath::FloorToInt(Stock.Release);
        if(!Loose) continue;
        Stock.Release-=Loose;
        DropProducts(Cabinet,{},Loose);
    }
    BraceGoods(*this,Dt);
}
