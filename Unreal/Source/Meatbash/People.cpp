#include "Simulation.h"
#include "StreetOutfits.h"
#include "Async/ParallelFor.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "Physics/Experimental/PhysScene_Chaos.h"

namespace
{
const V Joints[]={V(0,0,.47),V(0,-.06,.48),V(0,-.087,.265),V(0,-.11,.778),V(0,-.15,.608),
                  V(0,.06,.48),V(0,.087,.265),V(0,.11,.778),V(0,.15,.608),V(0,0,.828)};
const int Parents[]={-1,0,1,0,3,0,5,0,7,0};
constexpr double PedestrianHeight=176;
constexpr double BootPivot=.052;
constexpr double PivotReach=.066;
constexpr double ShoeIncrement=.02;
constexpr int HeelSteps=22,ToeSteps=96;

V TipOf(int Joint) {
    if(Joint==0) return Joints[9];
    if(Joint==9) return V(0,0,.99);
    // Every upper link ends at the next joint, including the elbow.
    if(Joint%2==1) return Joints[Joint+1];
    // Use the same ankle in the sole sweep, the knee solve and the
    // ragdoll. The forearm has a different length from the shin.
    if(Joint%4==2) return V(Joints[Joint].X,Joints[Joint].Y,BootPivot);
    return Joints[Joint]-Up*.18;
}
const V TornU(1.,.62,0.),TornV(0.,.49,1.);

// Match the contact to the closest point of the running pose once. Keep
// its rest-space coordinates so the damaged region follows the ragdoll.
void SplitFabric(FPedestrian& H,const FScan& D)
{
    H.Damaged=D.P;
    H.WoundDepth.Init(0,D.P.Num());
    H.TornPoints.Reset();H.FleshIndex.Reset();H.FleshUV.Reset();
    if(H.Model->GetNumSections()>1) H.Model->ClearMeshSection(1);
    TArray<int> Wound;
    Wound.Init(0,D.P.Num());
    if(H.Cuts.IsEmpty()) return;
    for(int k=0;k<H.Cuts.Num();k++) {
        const auto& W=H.Cuts[k];
        double Width=FMath::Clamp(.54+.24*FMath::Sqrt(W.Kg),.51,1.48);
        for(int i=0;i<D.P.Num();i++) {
            V Delta=D.P[i]-W.Center;
            double Distance=((Delta*V(1.2,.98,1.34)).Size()
                +.011*FMath::Sin(152*Delta.Z-51*Delta.X)+.009*FMath::Cos(139*Delta.Y+28*Delta.Z))/Width;
            if(Distance>.154) continue;
            const double Cut=1.-FMath::SmoothStep(.062,.131,Distance);
            const double Edge=1.-FMath::SmoothStep(.008,.04,FMath::Abs(Distance-.113));
            if(Cut<H.WoundDepth[i]) continue;
            Wound[i]=k;
            H.WoundDepth[i]=Cut;
            H.Damaged[i]=D.P[i]+D.N[i]*((Edge*.014-Cut*.039)*Width);
        }
    }
    TArray<int> Map;
    Map.Init(INDEX_NONE,D.P.Num());
    for(int i=0;i+2<D.Index.Num();i+=3) {
        double Weight=0;
        for(int j=0;j<3;j++) Weight+=H.WoundDepth[D.Index[i+j]];
        if(Weight<.57) continue;
        for(int j=0;j<3;j++) {
            int k=D.Index[i+j];
            if(Map[k]==INDEX_NONE) {
                Map[k]=H.TornPoints.Add(k);
                V U=(D.P[k]-H.Cuts[Wound[k]].Center)*4.3;
                H.FleshUV.Emplace(U|TornU,U|TornV);
            }
            H.FleshIndex.Add(Map[k]);
        }
    }
}

void AnimateCut(FPedestrian& H,const FScan& D)
{
    if(H.TornPoints.IsEmpty()) return;
    TArray<V> P,N;
    TArray<FProcMeshTangent> T;
    const int Count=H.TornPoints.Num();
    P.Reserve(Count); N.Reserve(Count); T.Reserve(Count);
    for(int i:H.TornPoints) {
        P.Add(H.Deformed[i]+H.Normals[i]*(.003+.007*H.WoundDepth[i]));
        N.Add(H.Normals[i]);
        // The cut follows a planar projection in the original scan.
        // Increasing U holds V fixed. Carry that direction through
        // the moving material frame, including mirrored surfaces.
        const V X=D.Tangents[i].TangentX,Y=H.ClothTangents[i].TangentX;
        const V Axis=TornV^D.N[i];
        const bool Reverse=(Axis|TornU)<0.;
        const V Along=Y*(Axis|X)+(N.Last()^Y)*(Axis|(D.N[i]^X));
        T.Emplace((Reverse?-Along:Along).GetSafeNormal(1.e-12,Y),Reverse);
    }
    if(H.Model->GetNumSections()<2||H.Model->GetProcMeshSection(1)->ProcVertexBuffer.IsEmpty())
        H.Model->CreateMeshSection(1,P,H.FleshIndex,N,H.FleshUV,{},T,false);
    else H.Model->UpdateMeshSection(1,P,N,H.FleshUV,{},T);
    // Once most of the flesh is gone there is no wound left to show.
    H.Model->SetMeshSectionVisible(1,H.Consumed()<.45f);
}

// How much of the flesh under each vertex has been eaten, and whether the
// vertex belongs to skin (face, hair, hands) that goes with the flesh.
// Recomputed only when a bite changes the meal, then reused every frame.
void EmptyMap(FPedestrian& H,const FScan& D)
{
    const int Count=D.P.Num();
    H.Emptied.SetNumUninitialized(2*Count);
    const double Front=H.Consumed()*1.32;
    ParallelFor(Count,[&](int i) {
        const V Rest=D.P[i];
        // Irregular, as a mouth takes it, not a growing sphere.
        const double Ragged=.045*FMath::Sin(31.*Rest.Z+17.*Rest.Y)+.03*FMath::Cos(43.*Rest.X-23.*Rest.Z);
        double E=FMath::Clamp((Front-V::Dist(Rest,H.BiteAt)+Ragged)/.26,0.,1.);
        E=E*E*(3.-2.*E);
        const auto B=D.Bones[i],W=D.Weights[i];
        const uint8 Joint[]={B.R,B.G,B.B,B.A},Weight[]={W.R,W.G,W.B,W.A};
        double Neck=0.;
        for(int k=0;k<4;++k) if(Joint[k]==9) Neck+=Weight[k]/255.;
        // The head above the collar, and the hands below the cuffs.
        const double Head=FMath::SmoothStep(.6,.97,Neck)*FMath::SmoothStep(.815,.84,Rest.Z);
        const double Hand=(B.R==4||B.R==8)?1.-FMath::SmoothStep(.463,.493,Rest.Z):0.;
        // Boots keep their shape. The foot inside still goes.
        if(Rest.Z<.13) E*=.3+.7*FMath::SmoothStep(.13,.16,Rest.Z);
        H.Emptied[i]=float(E);
        H.Emptied[Count+i]=float(FMath::Max(Head,Hand));
    });
    H.EmptiedFor=H.Eaten;
}

// Blood in the cloth: around each wound and, once feeding starts, through
// everything the body emptied out of. Bottom layers wick from the pool.
void SoakMap(FPedestrian& H,const FScan& D)
{
    const int Count=D.P.Num();
    H.Soak.SetNumUninitialized(Count);
    const bool Empty=H.Emptied.Num()==2*Count;
    ParallelFor(Count,[&](int i) {
        const V Rest=D.P[i];
        double Soak=0.;
        for(const auto& W:H.Cuts) {
            const double Reach=.09+.05*FMath::Min(1.f,W.Kg/4.f);
            Soak=FMath::Max(Soak,1.-FMath::SmoothStep(.35*Reach,Reach,V::Dist(Rest,W.Center)));
        }
        // Blood wicks into the fabric in broad irregular patches, heaviest
        // around the open wounds and the bite, leaving dry cloth between.
        const double Blot=.5+.3*FMath::Sin(13.*Rest.Y+7.*Rest.Z+1.3)*FMath::Cos(11.*Rest.Z-9.*Rest.X)
            +.2*FMath::Sin(29.*Rest.X+23.*Rest.Y-17.*Rest.Z);
        if(Empty) {
            const double Near=1.-FMath::SmoothStep(.12,.42,V::Dist(Rest,H.BiteAt));
            const double Patch=FMath::SmoothStep(.25,.95,Blot+.35*Near);
            Soak=FMath::Max(Soak,H.Emptied[i]*FMath::Max(Patch,.85*Near));
        }
        Soak=FMath::Clamp(Soak*(.8+.2*Blot),0.,1.);
        // Green marks fabric the body has left, so the material can show
        // the lining where the scan painted skin into the garment.
        const uint8 Left=Empty?uint8(FMath::RoundToInt(255.*(1.-FMath::Clamp(H.Emptied[i],0.f,1.f)))):255;
        H.Soak[i]=FColor(uint8(FMath::RoundToInt(255.*(1.-Soak))),Left,255,255);
    });
    H.SoakedCuts=H.Cuts.Num();
}

// Lay the emptied clothes on the street. Each limb's cloth is a tube that
// collapses into a flat double layer: the upper half of its circumference
// unrolls across the top, the lower half under it, and the two meet in a
// soft fold at the sides. Vertices blend their skinning joints so the
// garment stays one continuous surface across shoulders, hips and knees.
// Skin (face, hair, hands) shrinks away into the collar and cuffs.
void EmptyClothes(FPedestrian& H,const FScan& D,const FTransform* Pose)
{
    const int Count=D.P.Num();
    if(H.Emptied.Num()!=2*Count) return;
    V From[10],To[10],Axis[10],Side[10],Over[10];
    for(int j=0;j<10;++j) {
        From[j]=Pose[j].TransformPosition(Joints[j]);To[j]=Pose[j].TransformPosition(TipOf(j));
        Axis[j]=(To[j]-From[j]).GetSafeNormal(1.e-6,V::ForwardVector);
        Side[j]=(Axis[j]^Up).GetSafeNormal(1.e-6,V::RightVector);
        Over[j]=(Side[j]^Axis[j]).GetSafeNormal(1.e-6,Up);
    }
    ParallelFor(Count,[&](int i) {
        const double E=H.Emptied[i],Skin=H.Emptied[Count+i];
        if(E<=0.) return;
        V P=H.Deformed[i];
        const auto B=D.Bones[i],W=D.Weights[i];
        const uint8 Joint[]={B.R,B.G,B.B,B.A},Weight[]={W.R,W.G,W.B,W.A};
        if(Skin>0.) {
            // Shrink into the nearest opening: the collar or the cuff.
            const V Into=B.R==9||B.R==0?From[9]:To[B.R];
            P=FMath::Lerp(P,Into,E*Skin);
        }
        const V Rest=D.P[i];
        V Laid=V::ZeroVector;
        double Total=0.;
        for(int k=0;k<4;++k) {
            const int J=Joint[k];
            if(!Weight[k]||J>9) continue;
            const V Q=FMath::ClosestPointOnSegment(P,From[J],To[J]);
            const V R=P-Q;
            const double Across=R|Side[J],Above=R|Over[J];
            const double Radius=FMath::Sqrt(Across*Across+Above*Above);
            const double Angle=FMath::Atan2(Across,Above);
            // A deflated tube: the section squashes into a low ellipse, wider
            // than the limb was and a few centimetres high. Nested layers keep
            // their order because the outer garment has the larger radius.
            const double Top=.5+.5*FMath::Cos(Angle);
            // Broad soft folds along the limb and across it, not crumpled foil.
            const double Along=(Q-From[J])|Axis[J];
            const double Fold=.0038*FMath::Sin(17.*Along+2.*Angle+1.7*J)+.0016*FMath::Sin(31.*Along-3.*Angle+J);
            const double Lift=.0026+Radius*.24*Top+Fold*Top*(1.-Skin);
            const V Flat=V(Q.X,Q.Y,H.Ground[J])+Side[J]*(Across*1.38+Fold*.6*FMath::Cos(Angle));
            Laid+=(Flat+Up*Lift)*Weight[k];
            Total+=Weight[k];
        }
        if(Total<=0.) return;
        Laid/=Total;
        Laid.Z=FMath::Min(Laid.Z,P.Z);
        H.Deformed[i]=FMath::Lerp(P,Laid,E);
    });
}

// The garment as one welded surface: texture seams in a scan duplicate
// vertices at the same rest position. Built once per scan.
struct FDrapeGraph
{
    TArray<int32> Weld,Rep;            // vertex -> welded id, welded id -> a vertex
    TArray<FIntPoint> Edges,Bends,All; // cloth edges, cross-edge bending pairs, every edge
    TArray<FIntPoint> Rim;             // cloth edges on a hem, cuff or collar
    TArray<float> Length,Reach;
    TArray<uint8> Skin;                // welded id: face, hair or hands
};

const FDrapeGraph& DrapeGraph(const FScan& D,const FPedestrian& H)
{
    static TMap<const FScan*,TUniquePtr<FDrapeGraph>> Graphs;
    static FCriticalSection Lock;
    FScopeLock Hold(&Lock);
    if(const auto* Found=Graphs.Find(&D)) return **Found;
    auto& G=*Graphs.Add(&D,MakeUnique<FDrapeGraph>());
    const int32 Count=D.P.Num();
    G.Weld.SetNumUninitialized(Count);
    TMap<FIntVector,int32> Seen;
    for(int32 i=0;i<Count;++i) {
        const FIntVector Key(FMath::RoundToInt(D.P[i].X*1.e5),FMath::RoundToInt(D.P[i].Y*1.e5),FMath::RoundToInt(D.P[i].Z*1.e5));
        if(const int32* Id=Seen.Find(Key)) G.Weld[i]=*Id;
        else {G.Weld[i]=G.Rep.Add(i);Seen.Add(Key,G.Weld[i]);}
    }
    const int32 M=G.Rep.Num();
    G.Skin.Init(0,M);
    for(int32 i=0;i<Count;++i) if(H.Emptied[Count+i]>.5f) G.Skin[G.Weld[i]]=1;
    // Each edge with the vertices opposite it in its (up to two) faces.
    TMap<uint64,FIntVector> Faces;
    TMap<uint64,int32> Cloth;
    for(int32 t=0;t+2<D.Index.Num();t+=3) {
        const int32 W[3]={G.Weld[D.Index[t]],G.Weld[D.Index[t+1]],G.Weld[D.Index[t+2]]};
        if(W[0]==W[1]||W[1]==W[2]||W[0]==W[2]) continue;
        const bool Fabric=!G.Skin[W[0]]&&!G.Skin[W[1]]&&!G.Skin[W[2]];
        for(int k=0;k<3;++k) {
            const int32 A=FMath::Min(W[k],W[(k+1)%3]),B=FMath::Max(W[k],W[(k+1)%3]);
            if(Fabric) ++Cloth.FindOrAdd(uint64(A)<<32|uint32(B));
            FIntVector& Entry=Faces.FindOrAdd(uint64(A)<<32|uint32(B),FIntVector(-1,-1,0));
            if(Entry.Z==0) Entry.X=W[(k+2)%3]; else if(Entry.Z==1) Entry.Y=W[(k+2)%3];
            ++Entry.Z;
        }
    }
    for(const auto& [Key,Entry]:Faces) {
        const int32 A=int32(Key>>32),B=int32(Key&0xffffffffu);
        G.All.Emplace(A,B);
        if(G.Skin[A]||G.Skin[B]) continue;
        G.Edges.Emplace(A,B);
        G.Length.Add(float(V::Dist(D.P[G.Rep[A]],D.P[G.Rep[B]])));
        if(Cloth.FindRef(Key)==1) G.Rim.Emplace(A,B);
        if(Entry.Z==2&&Entry.X!=Entry.Y&&!G.Skin[Entry.X]&&!G.Skin[Entry.Y]) {
            G.Bends.Emplace(Entry.X,Entry.Y);
            G.Reach.Add(float(V::Dist(D.P[G.Rep[Entry.X]],D.P[G.Rep[Entry.Y]])));
        }
    }
    return G;
}

// Lay the emptied garment on the street once the body is gone: a short
// position-based cloth relaxation from the fallen pose. Each free vertex
// falls under gravity while every fabric edge keeps its sewn length, so
// tubes flatten into double layers and spread instead of shearing into
// shards. The ground under each vertex is raised a little in proportion
// to how high it started, which keeps the upper layer over the lower, and
// by a few broad folds across sleeves, trouser legs and the chest. Boots
// and anything not yet emptied stay where they are. Skin tucks under the
// nearest hem, where its triangles form the turned edge of the fabric.
void DrapeClothes(FPedestrian& H,const FScan& D)
{
    const double Start=FPlatformTime::Seconds();
    const FDrapeGraph& G=DrapeGraph(D,H);
    const int32 Count=D.P.Num(),M=G.Rep.Num();
    TArray<V> X;TArray<double> Floor;TArray<uint8> Free;
    X.SetNumUninitialized(M);Floor.SetNumUninitialized(M);Free.Init(0,M);
    TArray<float> Empty;Empty.Init(0.f,M);
    for(int32 i=0;i<Count;++i) Empty[G.Weld[i]]=FMath::Max(Empty[G.Weld[i]],H.Emptied[i]);
    constexpr double Base=.0016,Rise=.06,Wave=.016,Drop=.006;
    for(int32 u=0;u<M;++u) {
        const int32 i=G.Rep[u];
        X[u]=H.Deformed[i];
        const auto B=D.Bones[i],W=D.Weights[i];
        const uint8 Joint[]={B.R,B.G,B.B,B.A},Weight[]={W.R,W.G,W.B,W.A};
        double Ground=0.,Total=0.;
        for(int k=0;k<4;++k) if(Weight[k]&&Joint[k]<10) {Ground+=H.Ground[Joint[k]]*Weight[k];Total+=Weight[k];}
        Ground=Total>0.?Ground/Total:H.Ground[0];
        // Folds across a limb where the sleeve or trouser bunched, long
        // diagonal folds over the chest and back.
        const V Rest=D.P[i];
        const int J=FMath::Min<int>(B.R,9);
        double Swell;
        if(J!=0&&J!=9) {
            const V Axis=(TipOf(J)-Joints[J]).GetSafeNormal();
            const double Along=(Rest-Joints[J])|Axis;
            Swell=FMath::Sin(Along*48.+J*1.7)*(.6+.4*FMath::Sin(Along*17.+J));
        } else Swell=.8*FMath::Sin(Rest.Z*26.+Rest.Y*31.)+.4*FMath::Sin(Rest.Z*47.-Rest.Y*13.);
        Floor[u]=Ground+Base+Rise*FMath::Max(0.,X[u].Z-Ground)+Wave*FMath::Pow(FMath::Max(0.,Swell),1.5);
        Free[u]=!G.Skin[u]&&Empty[u]>=.5f;
    }
    auto Solve=[&X,&Free](const TArray<FIntPoint>& Pairs,const TArray<float>& Rest,double Stiff) {
        for(int32 e=0;e<Pairs.Num();++e) {
            const int32 A=Pairs[e].X,B=Pairs[e].Y;
            const bool FA=Free[A]!=0,FB=Free[B]!=0;
            if(!FA&&!FB) continue;
            const V Delta=X[B]-X[A];
            const double Length=Delta.Size();
            if(Length<1.e-9) continue;
            const V Fix=Delta*((Length-Rest[e])/Length*Stiff);
            if(FA&&FB) {X[A]+=Fix*.5;X[B]-=Fix*.5;}
            else if(FA) X[A]+=Fix;
            else X[B]-=Fix;
        }
    };
    for(int it=0;it<60;++it) {
        for(int32 u=0;u<M;++u) if(Free[u]) X[u].Z-=Drop;
        Solve(G.Edges,G.Length,.9);
        Solve(G.Bends,G.Reach,.4);
        for(int32 u=0;u<M;++u) if(Free[u]) X[u].Z=FMath::Max(X[u].Z,Floor[u]);
    }
    // Smooth away the polygon facets of the scan and the zigzag of its
    // panel edges: Taubin passes, which soften without shrinking.
    TArray<V> Sum;TArray<int32> Links;
    for(int pass=0;pass<24;++pass) {
        const double Step=pass%2?-.53:.5;
        Sum.Init(V::ZeroVector,M);Links.Init(0,M);
        for(const auto& E:G.Edges) {Sum[E.X]+=X[E.Y];Sum[E.Y]+=X[E.X];++Links[E.X];++Links[E.Y];}
        for(int32 u=0;u<M;++u) if(Free[u]&&Links[u]) {
            X[u]+=(Sum[u]/Links[u]-X[u])*Step;
            X[u].Z=FMath::Max(X[u].Z,Floor[u]);
        }
    }
    // Straighten the outline itself: the same passes along each hem, cuff
    // and collar only, so a cut edge of the scan lies as one sewn line.
    for(int pass=0;pass<16;++pass) {
        const double Step=pass%2?-.53:.5;
        Sum.Init(V::ZeroVector,M);Links.Init(0,M);
        for(const auto& E:G.Rim) {Sum[E.X]+=X[E.Y];Sum[E.Y]+=X[E.X];++Links[E.X];++Links[E.Y];}
        for(int32 u=0;u<M;++u) if(Free[u]&&Links[u]==2) {
            X[u]+=(Sum[u]/2.-X[u])*Step;
            X[u].Z=FMath::Max(X[u].Z,Floor[u]);
        }
    }
    // Skin goes under the nearest cloth, reached through the mesh.
    TArray<int32> From;From.SetNumUninitialized(M);
    for(int32 u=0;u<M;++u) From[u]=G.Skin[u]?INDEX_NONE:u;
    for(int pass=0;pass<96;++pass) {
        bool Open=false;
        for(const auto& E:G.All) {
            if(From[E.X]==INDEX_NONE&&From[E.Y]!=INDEX_NONE) From[E.X]=From[E.Y];
            else if(From[E.Y]==INDEX_NONE&&From[E.X]!=INDEX_NONE) From[E.Y]=From[E.X];
            else if(From[E.X]==INDEX_NONE||From[E.Y]==INDEX_NONE) Open=true;
        }
        if(!Open) break;
    }
    H.Drape.SetNumUninitialized(Count);
    H.DrapeFrom.SetNumUninitialized(Count);
    for(int32 i=0;i<Count;++i) {
        const int32 u=G.Weld[i];
        if(!G.Skin[u]) {H.Drape[i]=X[u];H.DrapeFrom[i]=i;continue;}
        const int32 s=From[u];
        if(s==INDEX_NONE) {
            // An island of skin with no cloth around it sinks out of sight.
            H.Drape[i]=V(X[u].X,X[u].Y,Floor[u]-.03);H.DrapeFrom[i]=i;continue;
        }
        H.Drape[i]=V(X[s].X,X[s].Y,Floor[s]-.008);
        H.DrapeFrom[i]=G.Rep[s];
    }
    UE_LOG(LogTemp,Display,TEXT("Draped %s: %d vertices, %d welded, %d edges, %d bends, %d hem in %.1f ms"),
        *H.Id,Count,M,G.Edges.Num(),G.Bends.Num(),G.Rim.Num(),(FPlatformTime::Seconds()-Start)*1000.);
}

// Shade the collapsed cloth from its own folds: area-weighted face normals
// of the laid surface, blended in as far as each vertex has emptied.
void ClothNormals(FPedestrian& H,const FScan& D)
{
    const int Count=D.P.Num();
    if(H.Emptied.Num()!=2*Count) return;
    TArray<V> Sum;
    Sum.Init(V::ZeroVector,Count);
    // Which way the scan's triangles wind, from its own rest normals.
    double Winding=0.;
    for(int t=0;t+2<D.Index.Num()&&t<3000;t+=3) {
        const int A=D.Index[t],B=D.Index[t+1],C=D.Index[t+2];
        Winding+=((D.P[C]-D.P[A])^(D.P[B]-D.P[A]))|(D.N[A]+D.N[B]+D.N[C]);
    }
    const double Sign=Winding<0.?-1.:1.;
    // Accumulate over welded vertices so texture seams shade smoothly.
    const FDrapeGraph& G=DrapeGraph(D,H);
    for(int t=0;t+2<D.Index.Num();t+=3) {
        const int A=D.Index[t],B=D.Index[t+1],C=D.Index[t+2];
        if(H.Emptied[A]<=0.f&&H.Emptied[B]<=0.f&&H.Emptied[C]<=0.f) continue;
        const V Face=(H.Deformed[C]-H.Deformed[A])^(H.Deformed[B]-H.Deformed[A]);
        Sum[G.Weld[A]]+=Face;Sum[G.Weld[B]]+=Face;Sum[G.Weld[C]]+=Face;
    }
    const bool Draped=H.Drape.Num()==Count;
    ParallelFor(Count,[&](int i) {
        const double E=H.Emptied[i];
        if(E<=0.) return;
        // A tucked skin vertex takes the shading of the hem it lies under.
        const int From=Draped?H.DrapeFrom[i]:i;
        const V Folded=Sum[G.Weld[From]].GetSafeNormal()*Sign;
        if(Folded.IsZero()) return;
        H.Normals[i]=FMath::Lerp(H.Normals[i],Folded,E).GetSafeNormal(1.e-6,Folded);
    });
}
// The same phase drives the upper body, ankle goals and support.
// Tracks 10 and 11 store the step clock and spinal alignment.
// The last two carry the direction from each wrist to its knuckles.
struct FGait
{
    static constexpr int Poses=48,Tracks=14,Takes=9;
    enum { Rest,Walk,SecondWalk,Jog,Shield,Run,Dash,Launch,PushOffStart };
    FVector3f Keys[Takes][Poses][Tracks];
    float StartGaze[2][Poses];
    FGait() {
        TArray<uint8> Bytes;
        const FString File=FPaths::ProjectContentDir()/TEXT("Anatomy/People.gait");
        if(!FFileHelper::LoadFileToArray(Bytes,*File)||Bytes.Num()!=sizeof(Keys)+sizeof(StartGaze)+8||
            FMemory::Memcmp(Bytes.GetData(),"Gait09\0",8)!=0)
            UE_LOG(LogTemp,Fatal,TEXT("Missing or incompatible motion capture %s"),*File);
        FMemory::Memcpy(Keys,Bytes.GetData()+8,sizeof(Keys));
        FMemory::Memcpy(StartGaze,Bytes.GetData()+8+sizeof(Keys),sizeof(StartGaze));
    }
    double StartPitch(double Phase,bool Turning,double ToePhase) const {
        // Use the same non-looping clock as the upper body. Mirroring
        // changes bearing but leaves the pitch of the eyes unchanged.
        const double Frame=FMath::Clamp((Turning?FMath::Max(Phase,ToePhase):Phase)*Poses,0.,double(Poses-1));
        const int Key=FMath::FloorToInt(Frame);
        const auto& Pitch=StartGaze[Turning?1:0];
        return FMath::Lerp(double(Pitch[Key]),double(Pitch[FMath::Min(Key+1,Poses-1)]),Frame-Key);
    }
    V At(int Clip,double Phase,int Track) const {
        const double Frame=(Clip==Launch||Clip==PushOffStart)?FMath::Clamp(Phase*Poses,0.,double(Poses-1)):FMath::Frac(Phase)*Poses;
        int A=FMath::FloorToInt(Frame);
        return FMath::Lerp(V(Keys[Clip][A][Track]),V(Keys[Clip][(A+1)%Poses][Track]),Frame-A);
    }
    double Stance(double Pace) const {
        const double Fast=FMath::SmoothStep(381.,608.,Pace);
        const double Contact=FMath::Lerp(double(Keys[Run][0][10].Z),double(Keys[Dash][0][10].Z),Fast);
        return FMath::Lerp(.553,FMath::Lerp(.358,Contact,FMath::SmoothStep(196.,377.,Pace)),
            FMath::SmoothStep(95.,182.,Pace));
    }
    double AdvanceFromRest(double Phase,double TravelCm,double StrideCm) const {
        // Phase zero is loaded. At .5 the opposite heel arrives.
        // Invert the measured travel curve up to the second release.
        // A straight blend in time lifts the rear toe under the hips.
        const double Release=.5+At(Launch,.75,10).Z;
        if(Phase<0.||Phase>=Release) return TravelCm/StrideCm;
        const double Target=At(Launch,Phase,10).Y+TravelCm/PedestrianHeight;
        const double End=At(Launch,Release,10).Y;
        if(Target>=End) return Release-Phase+(Target-End)*PedestrianHeight/StrideCm;
        int Key=FMath::FloorToInt(Phase*Poses);
        while(Key+1<Poses-1&&Keys[Launch][Key+1][10].Y<Target) ++Key;
        const double A=Keys[Launch][Key][10].Y,B=Keys[Launch][Key+1][10].Y;
        return (Key+(Target-A)/(B-A))/Poses-Phase;
    }
    static bool UpperTrack(int Track) {
        return (Track>=1&&Track<=3)||Track==6||Track==7||Track>=11;
    }
    V FromRest(double Phase,int Track,bool Mirror,bool Turning,double ToePhase=0.) const {
        // Launch is filmed with the left foot driving. Exchange the
        // arms and legs for a turn that loads the right foot first.
        int Id=Track;
        if(Mirror&&Track>=2&&Track<10) Id+=Track<6?4:-4;
        if(Mirror&&Track>=12) Id=Track==12?13:12;
        // World steering already carries the feet around the corner.
        // Match the turning take to the loaded toe and next heel from
        // the driving take. Keep its extra reach at the shoulders.
        V Key=Turning&&UpperTrack(Track)?At(PushOffStart,FMath::Max(Phase,ToePhase),Id):At(Launch,Phase,Id);
        if(Track==11&&Turning) Key.Y=At(Launch,Phase,Id).Y;
        if(Mirror) {
            if(Track==1) {Key.X*=-1;Key.Z*=-1;}
            else if(Track==10) Key.X*=-1;
            else if(Track==11) {Key.X*=-1;Key.Y*=-1;}
            else Key.Y*=-1;
        }
        return Key;
    }
};

// Move the sleeve away from the jacket and allow the wrist to turn in.
void ClearSleeve(V& Lift,V& Reach,double Offset,double UpperLength,double LowerLength)
{
    const V Span=Lift*UpperLength+Reach*LowerLength;
    Lift=(Lift+V::RightVector*Offset).GetSafeNormal();
    Reach=(Reach-V::RightVector*(Offset*.52)).GetSafeNormal();
    if(Offset==0.) return;
    // The lateral clearances fix both Y coordinates. Keep the captured
    // elbow bend (shoulder-to-wrist distance) and swing in the XZ plane.
    const double Across=Lift.Y*UpperLength+Reach.Y*LowerLength;
    const double Radius2=Span.SizeSquared()-Across*Across;
    const V Axis=V(Span.X,0.,Span.Z).GetSafeNormal();
    if(Radius2<=1.e-8||Axis.IsZero()) return;
    const double Radius=FMath::Sqrt(Radius2);
    const double A2=UpperLength*UpperLength*(1.-Lift.Y*Lift.Y);
    const double B2=LowerLength*LowerLength*(1.-Reach.Y*Reach.Y);
    const double Along=(Radius2+A2-B2)/(2.*Radius);
    const double Height2=A2-Along*Along;
    // A straight arm may need all its reach to clear the coat.
    // Keep that collision fit when both constraints cannot be met.
    if(Height2<=0.) return;
    const V Bend(-Axis.Z,0.,Axis.X);
    const V Elbow=Axis*Along+Bend*(((Bend|Lift)<0.?-1.:1.)*FMath::Sqrt(Height2));
    const V Hand=Axis*Radius-Elbow;
    Lift=V(Elbow.X/UpperLength,Lift.Y,Elbow.Z/UpperLength);
    Reach=V(Hand.X/LowerLength,Reach.Y,Hand.Z/LowerLength);
}

int NearestSurface(const FPedestrian& H,const FScan& D,V Hit)
{
    const V Local=H.Model->GetComponentTransform().InverseTransformPosition(Hit);
    const auto& Pose=H.Deformed.IsEmpty()?D.P:H.Deformed;
    int Nearest=0;
    double Best=DBL_MAX;
    for(int i=0;i<D.PedestrianPoints;i++) {
        const double Distance=V::DistSquared(Local,Pose[i]);
        if(Distance<Best) {Best=Distance;Nearest=i;}
    }
    return Nearest;
}

// A contact interrupts the current step. Turn the struck shoulder
// away from the contact and give the free arm time to catch the fall.
struct FShoulderReply {
    FPedestrian* To;
    V Normal,Point,Route;
    double Side,Turn,Balance;
    bool Hand,Falling;

    void Apply() const {
        To->OffBalance=Balance;
        To->StruckSide=Side;
        To->Rebound=Normal;
        To->HitPoint=Point;
        To->HandContact={INDEX_NONE,INDEX_NONE};
        To->HitTurn=Turn;
        To->HandFirst=Hand;
        To->Stumble=.491;
        To->Decision=0.f;
        To->Route=Route;
        To->Falling=Falling;
    }
};
using FShoulderReplies=TArray<FShoulderReply,TInlineAllocator<2>>;

void CheckShoulder(FPedestrian& H,V Normal,double Closing,double Side,double Wet,V Point,bool Hand,
    FShoulderReplies* Later=nullptr)
{
    if(Closing<91.||H.Stumble>.0||H.Down||H.Escaped) return;
    if(Later&&Later->ContainsByPredicate([&](const FShoulderReply& R){return R.To==&H;})) return;
    // Keep the moment arm, approach and speed at contact, even if the
    // other walker still needs to finish the incoming step.
    const FShoulderReply Reply{&H,Normal,Point,Dir(H.Heading+Normal*1.4),Side,
        FMath::Clamp(((Point-H.Body->GetComponentLocation())^Normal).Z/21.,-1.,1.),
        FMath::Clamp((Closing-76.)/377.,.0,1.15),Hand,
        Closing>471.-94.*Wet+(Hand?59.:0.)&&H.Speed>163.};
    if(Later) Later->Add(Reply);
    else Reply.Apply();
}

// Carry each authored frame through the change of the surrounding
// cloth. A single vertex's swing does not describe the fold next to it.
struct FHemShade {
    struct FFrame { V Area,Warp; } State[2];
    V Shift;
};

// The back panel is held by the two shoulder blades. The share
// already carried by a blade cannot also swing freely at the ribs.
constexpr double BladeRoot=.02,BladeEdge=.066;
static double BladeShare(double Width)
{
    return FMath::SmoothStep(BladeRoot,BladeEdge,Width);
}

// The same seam spans one sleeve radius about the humerus socket
// for the twist and for the cloth sewn across the shoulder.
constexpr double SleeveRadius=6./PedestrianHeight;
static double SleeveCap(double Width)
{
    return FMath::SmoothStep(.075,Joints[7].Y+.5*SleeveRadius,Width);
}

static double YokeShare(V X)
{
    const double Width=FMath::Abs(X.Y);
    const double Band=FMath::SmoothStep(.655,.73,X.Z)*(1.-FMath::SmoothStep(Joints[3].Z,.81,X.Z));
    const double Outer=BladeShare(Width)*(1.-FMath::SmoothStep(.11,.155,Width));
    return .5*Band*Outer*FMath::SmoothStep(.0,.045,-X.X);
}

static bool LooseBack(V X)
{
    return X.Z>.57&&X.Z<.747&&X.X<-.075&&FMath::Abs(X.Y)<Joints[7].Y;
}

// The trousers end at |Y|=.1162 beneath the untucked hem. Use the
// dominant garment joint to exclude sleeves that pass beside the hips.
static constexpr double TrouserEdge=.117;
static bool SidePleat(const FScan& D,int i)
{
    const V X=D.P[i];
    const int Lead=D.Bones[i].R;
    return X.X>=-.092&&X.X<.02&&FMath::Abs(X.Y)>TrouserEdge&&(Lead==0||Lead==1||Lead==5);
}

static double PleatArc(double FreeLength,double Sweep)
{
    return FreeLength*Sweep/FMath::Sqrt(FreeLength*FreeLength+Sweep*Sweep);
}

using FClothShifts=TArray<FHemShade,TInlineAllocator<512>>;
static void ShadeCloth(const FScan& D,FPedestrian& H,FClothShifts& Work,const FTransform* Chest=nullptr)
{
    if(!Chest&&!Work.ContainsByPredicate([](const FHemShade& S){return !S.Shift.IsZero();})) return;
    const auto& Slots=Chest?D.YokeSlots:D.HemSlots;
    for(int k:(Chest?D.YokeFaces:D.HemFaces)) {
        const int* Face=D.Index.GetData()+k;
        const auto B=D.UV[Face[1]]-D.UV[Face[0]], C=D.UV[Face[2]]-D.UV[Face[0]];
        const double Det=B^C;
        const FIntPoint* Slot[3];
        V Old[3],Now[3];
        for(int j=0;j<3;++j) {
            Slot[j]=Slots.Find(Face[j]);
            Now[j]=H.Deformed[Face[j]];
            Old[j]=Chest?D.P[Face[j]]:(Slot[j]?Now[j]-Work[Slot[j]->X].Shift:Now[j]);
        }
        // Match LoadScan's normalized UV derivative per triangle.
        auto AddFrame=[&](V U,V W,int Frame) {
            const V Area=W^U;
            const V Warp=FMath::Abs(Det)<1.e-10?V::ZeroVector:((U*C.Y-W*B.Y)/Det).GetSafeNormal();
            for(auto* S:Slot) if(S) {
                Work[S->Y].State[Frame].Area+=Area;
                Work[S->X].State[Frame].Warp+=Warp;
            }
        };
        AddFrame(Old[1]-Old[0],Old[2]-Old[0],0);
        AddFrame(Now[1]-Now[0],Now[2]-Now[0],1);
    }
    for(const auto& Corner:Slots) {
        const int i=Corner.Key;
        const auto& Smooth=Work[Corner.Value.Y];
        const auto& Grain=Work[Corner.Value.X];
        // The loose hem already has a bent base pose. On the yoke,
        // varying shares of arm and rib travel bend the panel itself.
        auto Base=[&](V Axis){return Chest?Chest->TransformVector(Axis):Axis;};
        const V From=Base(Smooth.State[0].Area.GetSafeNormal(1.e-20)),To=Smooth.State[1].Area.GetSafeNormal(1.e-20);
        if(From.IsZero()||To.IsZero()) continue;
        const FQuat Bend=FQuat::FindBetweenNormals(From,To);
        const V N=Chest?Base(D.N[i]):H.Normals[i],Next=Bend.RotateVector(N);
        V& T=H.ClothTangents[i].TangentX;
        if(Chest) T=Base(D.Tangents[i].TangentX);
        const V U=V::VectorPlaneProject(Base(Grain.State[0].Warp),N).GetSafeNormal();
        const V W=V::VectorPlaneProject(Grain.State[1].Warp,Next).GetSafeNormal();
        // Keep the artist's offset in the UV frame and the atlas handedness.
        T=U.IsZero()||W.IsZero()?Bend.RotateVector(T):(W*(T|U)+(Next^W)*(T|(N^U))).GetSafeNormal();
        H.Normals[i]=Next;
    }
}

// At the lowest point of the sole, d(ankle height)/d(roll) is
// the horizontal distance ahead of the ankle.
double SoleStation(const FScan& Scan,int Side,double Roll)
{
    const double A=FMath::Max(-HeelSteps*ShoeIncrement,Roll-.5*ShoeIncrement);
    const double B=FMath::Min(ToeSteps*ShoeIncrement,Roll+.5*ShoeIncrement);
    return (Scan.AnkleLift(Side,B).Y-Scan.AnkleLift(Side,A).Y)/(B-A);
}

void Deform(FPedestrian& H,const FScan& D,const FTransform* Pose,double Now,double Gravity)
{
    const auto& Source=H.Damaged.IsEmpty()?D.P:H.Damaged;
    const bool WithHistory=H.Deformed.Num()==D.P.Num()&&Now-H.LastSkinTime<.076&&Now>H.LastSkinTime;
    const double SkinDt=Now-H.LastSkinTime;
    H.LastSkinTime=Now;
    // The local pose carries knee flexion. The model also descends
    // with the grade. Sample both over the same visible interval.
    const V SkinPosition=H.Model->GetComponentLocation();
    const V SkinTravel=SkinPosition-H.LastSkinPosition;
    const double GradeLag=-SkinTravel.Z/PedestrianHeight;
    H.LastSkinPosition=SkinPosition;
    H.PreviousXY.SetNumUninitialized(D.P.Num());
    H.PreviousZ.SetNumUninitialized(D.P.Num());
    H.Deformed.SetNumUninitialized(D.P.Num());
    H.Normals.SetNumUninitialized(D.P.Num());
    H.ClothTangents.SetNumUninitialized(D.P.Num());
    // Recover the pelvis frame from the two solved hips. The waist
    // connects it to the rotated chest without twisting the belt and
    // both thigh roots in the direction of the leading arm.
    FTransform Pelvis;
    double Shear=0.;
    if(!H.Down) {
        const V Left=Pose[1].TransformPosition(Joints[1]);
        const V Right=Pose[5].TransformPosition(Joints[5]);
        const FQuat Rotation=FQuat::FindBetweenNormals(V::RightVector,(Right-Left).GetSafeNormal(1.e-6,V::RightVector));
        Pelvis=FTransform(Rotation,(Left+Right)*.5-Rotation.RotateVector((Joints[1]+Joints[5])*.5));
        // The waist twists from the hips to the ribs. Motion of
        // the collarbones above that seam belongs to the yoke alone.
        const V Ribs=Pose[0].TransformVector(V::RightVector);
        Shear=(Dir(Right-Left)^Dir(Ribs)).Z;
    }
    const auto* Outfit=StreetOutfit(H.Id);
    const bool Detailed=Outfit&&Outfit->Detailed();
    // The scan has no collarbone joint. Recover each one from the
    // solved socket, leaving the upper-arm rotation to the sleeve.
    // The reference shoulder root lies 42/177 of the way out.
    FTransform Blade[2];
    V CapUp[2],SleeveAxis[10];
    double Hanging[2]{};
    double Unroll[10]{},CapTwist[10]{};
    for(int Link:{3,4,7,8}) {
        // Keep the same distribution after a fall.
        const FQuat Bound=H.Down&&H.AtImpact.IsValidIndex(Link)?
            H.AtImpact[Link].GetRotation():Pose[Link].GetRotation();
        SleeveAxis[Link]=(TipOf(Link)-Joints[Link]).GetSafeNormal();
        const V Ray=Bound.RotateVector(SleeveAxis[Link]);
        const V Front=Bound.GetForwardVector();
        const V Seam=FQuat::FindBetweenNormals(SleeveAxis[Link],Ray).GetForwardVector();
        Unroll[Link]=FMath::Atan2((Front^Seam)|Ray,Front|Seam);
        // The sewn end swings from the leaning chest. Turning about the
        // rest axis alone loses that frame when the elbow swings back.
        if(Detailed&&(Link==3||Link==7)&&(!H.Down||H.AtImpact.IsValidIndex(0))) {
            const FQuat Chest=(H.Down?H.AtImpact[0]:Pose[0]).GetRotation();
            const FQuat Swing=FQuat::FindBetweenNormals(Chest.RotateVector(SleeveAxis[Link]),Ray);
            const V SewnFront=Swing.RotateVector(Chest.GetForwardVector());
            CapTwist[Link]=FMath::Atan2((Seam^SewnFront)|Ray,Seam|SewnFront);
        }
    }
    for(int b=0;b<2;++b) {
        const int Arm=3+4*b;
        if(H.Down||!Detailed) continue;
        const V Socket=Joints[Arm];
        const V Inner(0.,Socket.Y*(42./177.),Socket.Z);
        const V Base=Pose[0].TransformPosition(Inner);
        const V Reach=Pose[Arm].TransformPosition(Socket)-Base;
        const FQuat Swing=FQuat::FindBetweenVectors(Pose[0].TransformVector(Socket-Inner),Reach);
        const FQuat Turn=Swing*Pose[0].GetRotation();
        Blade[b]=FTransform(Turn,Base-Turn.RotateVector(Inner));
        // A hanging sleeve gathers against the yoke. Release the fold
        // as the elbow comes level with the shoulder.
        CapUp[b]=Turn.RotateVector(Up);
        const V UpperLink=Pose[Arm].TransformVector(Joints[Arm+1]-Socket);
        Hanging[b]=FMath::SmoothStep(0.,SleeveRadius,-(UpperLink|CapUp[b]));
    }
    const double Rush=H.Down?0.:FMath::SmoothStep(86.,367.,double(H.Speed));
    // The bottom of a loose jacket swings below the belt. Its return
    // time follows the hanging length in cm. Use the existing previous
    // pose so an offscreen interval never drags the next frame.
    constexpr double Belt=.531;
    constexpr double FoldDepth=.015;
    V CoatSlip[2]={V::ZeroVector,V::ZeroVector},WaistStep=V::ZeroVector;
    const double Slack=FoldDepth*FMath::Max(0.,1.-FMath::Abs(Shear));
    const double Hem=Outfit?Outfit->Hem:0.;
    // The moving belt and street acceleration already drive the loose
    // cloth. A runner braking into a turn can have very little forward
    // speed while the back of the belt sweeps quickly around the hips.
    const double Rate=!H.Down&&H.Speed>0.f&&Hem>0.&&Hem<Belt&&Gravity>0.?
        FMath::Sqrt(Gravity/((Belt-Hem)*PedestrianHeight)):0.;
    const bool Trail=WithHistory&&H.LastCoatFrame.IsSet()&&Rate>0.;
    double RearSwing=0.,SideSwing=0.;
    FQuat FrameTurn=FQuat::Identity;
    if(!H.Down&&Hem>0.) {
        // The belt and cloth are both saved in the previous model
        // frame. Carry them through the change of street heading.
        const FQuat CoatFrame=H.Model->GetComponentQuat();
        // One free panel below the moving belt. Keep its lateral speed
        // through a reversal. Solve the small-angle pendulum with the
        // same drag rate as the outward fold, over the whole pose interval.
        const V Anchor=Pelvis.TransformPosition(V(-.092,0.,Belt));
        const FVector2D WaistXY(Pelvis.TransformPosition((Joints[1]+Joints[5])*.5));
        // Track the rib motion at both sides of the back panel. The
        // midpoint alone misses a twist. The sewn portion already rides
        // the blade and its share is removed from the free cloth below.
        V Yoke[2];
        for(int b=0;b<2;++b) {
            const V End(-.092,Joints[3+4*b].Y,.747);
            // Match the sewn point at the top of the free panel.
            // A collarbone can advance even when the ribs are still.
            V Stitch=Pose[0].TransformPosition(End);
            if(Detailed) {
                // Each hanger drives a half-panel. Integrate the sewn
                // share across its width, including the fixed centre.
                // The mean of the smooth transition is one half.
                const double Mean=1.-.5*(BladeRoot+BladeEdge)/FMath::Abs(End.Y);
                // The shoulder draws the cloth at the socket. Rotating
                // the entire back seam about the clavicle would add the
                // jacket's depth to the lever and cancel torso swing.
                const V Socket=Joints[3+4*b];
                Stitch+=(Blade[b].TransformPosition(Socket)-Pose[0].TransformPosition(Socket))*(YokeShare(End)*Mean);
                // The sleeve also pulls on the rear seam as the elbow
                // swings around a seated socket. Count only the swing
                // relative to the blade, leaving axial twist to the cuff.
                // One sleeve radius tapering to zero across the half
                // panel gives a 2.51 cm lever (2.52/2.57 on the scan).
                const int Arm=3+4*b;
                const V Axis=SleeveAxis[Arm];
                const FQuat Swing=FQuat::FindBetweenNormals(Blade[b].TransformVector(Axis),Pose[Arm].TransformVector(Axis));
                const V Lever=Blade[b].TransformVector(End-Socket);
                Stitch+=(Swing.RotateVector(Lever)-Lever)*(.5*SleeveRadius/FMath::Abs(Socket.Y));
            }
            Yoke[b]=CoatFrame.RotateVector(Stitch);
        }
        if(Trail) {
            FrameTurn=CoatFrame.Inverse()*H.LastCoatFrame.GetValue();
            const V AcrossBelt=Pelvis.TransformVector(V::RightVector);
            // The hips advance over the rolling shoe inside the pose.
            // Count that translation once in street acceleration. Only
            // the sweep about the hips remains in the local belt frame.
            WaistStep=V(WaistXY,0.)-FrameTurn.RotateVector(V(H.LastWaistXY,0.));
            const double BeltSpeed=((Anchor-FrameTurn.RotateVector(H.LastBelt)-WaistStep)|AcrossBelt)/SkinDt;
            // Keep the panel's street momentum as the feet redirect
            // the runner. Difference velocity in world space before
            // projecting onto the new belt, so steady travel cancels.
            const bool PriorSpeed=H.LastCoatSpeed.IsSet();
            const V StreetSpeed=SkinTravel/SkinDt;
            const FVector2D WaistSpeed=FVector2D(StreetSpeed)+FVector2D(CoatFrame.RotateVector(WaistStep))*(PedestrianHeight/SkinDt);
            const FVector2D Change=WaistSpeed-H.LastCoatSpeed.Get(WaistSpeed);
            H.LastCoatSpeed=WaistSpeed;
            // A loose panel hangs along effective gravity. Its rearward
            // offset at the hem is the hanging length times a/g.
            const V AlongBelt=CoatFrame.RotateVector(Pelvis.TransformVector(V::ForwardVector));
            RearSwing=(Belt-Hem)*(Change|FVector2D(AlongBelt))/(Gravity*SkinDt);
            const double SideKick=(Change|FVector2D(CoatFrame.RotateVector(AcrossBelt)))/PedestrianHeight;
            const double Position=H.HemSwing.X,Relative=H.HemSwing.Y-BeltSpeed-SideKick;
            const double Decay=.5*Rate,Frequency=FMath::Sqrt(3.)*Decay;
            double Sine,Cosine;
            FMath::SinCos(&Sine,&Cosine,Frequency*SkinDt);
            const double Loss=FMath::Exp(-Decay*SkinDt);
            const double C=Cosine*Loss,S=Sine*Loss/Frequency;
            const bool CarriedPanel=PriorSpeed&&!H.HemSwing.IsZero();
            H.HemSwing.X=Position*(C+Decay*S)+Relative*S;
            H.HemSwing.Y=BeltSpeed+Relative*(C-Decay*S)-Rate*Rate*Position*S;
            // The first impulse starts at the back. Once the panel is
            // moving, the new offset selects the free hip even if the
            // hem crossed centre during this skin interval.
            if(CarriedPanel) SideSwing=H.HemSwing.X;
            // The hanging panel is carried by the yoke. At steady road
            // speed the spine still moves with each loaded step. Keep
            // absolute cloth velocity, seeding it from the first interval.
            for(int b=0;b<2;++b) {
                const V BackSpeed=StreetSpeed/PedestrianHeight+(Yoke[b]-H.LastYoke[b])/SkinDt;
                const V RelativeBack=PriorSpeed?H.CoatVelocity[b]-BackSpeed:V::ZeroVector;
                H.CoatVelocity[b]=BackSpeed+RelativeBack*(C-Decay*S)-H.CoatOffset[b]*(Rate*Rate*S);
                H.CoatOffset[b]=H.CoatOffset[b]*(C+Decay*S)+RelativeBack*S;
                CoatSlip[b]=CoatFrame.UnrotateVector(H.CoatOffset[b]);
            }
        } else {
            H.HemSwing=FVector2D::ZeroVector;
            for(int b=0;b<2;++b) H.CoatVelocity[b]=H.CoatOffset[b]=V::ZeroVector;
            H.LastCoatSpeed.Reset();
        }
        H.LastBelt=Anchor;
        H.LastWaistXY=WaistXY;
        for(int b=0;b<2;++b) H.LastYoke[b]=Yoke[b];
        H.LastCoatFrame=CoatFrame;
    } else H.LastCoatFrame.Reset();
    const double Breath=.5+.5*FMath::Sin(2.*H.Cycle+.37);
    const double Flinch=FMath::Clamp(H.Cower+H.OffBalance*H.Stumble,0.,1.);
    const double Alarm=H.Down?0.:FMath::Max(Flinch,Rush*(.49+.34*Breath));
    double Grasp[2];
    for(int b=0;b<2;++b) {
        const double Sign=b?1.:-1.;
        const bool Bracing=H.Falling||(H.Stumble>0.&&Sign==H.StruckSide);
        Grasp[b]=Bracing||H.Down?0.:(1.-Flinch)*(.17+Rush*(.56+.167*Sign*FMath::Sin(H.Cycle)));
    }
    // Each boot has one ankle frame. Read the component rotation on
    // the game thread, then skin disjoint vertices from the same pose.
    V Heel[2],BootOrigin[2];
    FQuat SoleTurn[2];
    if(!H.Down) {
        const double Heading=H.Model->GetComponentRotation().Yaw;
        for(int Side=0;Side<2;Side++) {
            const int Shin=2+Side*4;
            const V Ankle=TipOf(Shin);
            const double Yaw=FMath::FindDeltaAngleDegrees(Heading,H.FootYaw[Side]);
            const FQuat BootYaw(Up,FMath::DegreesToRadians(Yaw)),BootRoll(V::RightVector,H.FootPitch[Side]);
            SoleTurn[Side]=BootYaw*BootRoll;
            Heel[Side]=Pose[Shin].TransformPosition(Ankle);
            BootOrigin[Side]=V(Ankle.X,Ankle.Y,BootPivot);
            // The shoe, including its yaw and toe roll, has the same
            // bearing in the wet-road reflection as in the skinned mesh.
            const auto& Box=D.Outsole[Side];
            H.ShoeShade[Side]=H.ShoeAxis[Side]=FLinearColor::Transparent;
            if(Box.IsValid) {
                const double Width=Box.GetExtent().Y;
                V Local=Box.GetCenter();
                Local.Z=Box.Min.Z+Width;
                // The two caps fit inside the flat tread. As it rolls,
                // the low cap transfers to the measured toe or heel
                // over one radius of rise. The other end lifts with it.
                Local=BootRoll.RotateVector(Local);
                const double Pitch=FMath::Clamp(H.FootPitch[Side],-HeelSteps*ShoeIncrement,ToeSteps*ShoeIncrement);
                const V TreadAxis=BootRoll.GetForwardVector();
                const double Rise=Box.GetSize().X*FMath::Abs(TreadAxis.Z);
                const double Span=FMath::Max(0.,Box.GetSize().X-2.*Width);
                const V ToFree=TreadAxis*(TreadAxis.Z>0.?Span:-Span);
                Local.X=FMath::Lerp(Local.X-.5*ToFree.X,SoleStation(D,Side,Pitch),FMath::SmoothStep(0.,Width,Rise));
                Local.Z=Width-BootPivot-D.AnkleLift(Side,Pitch).Y;
                const auto& SkinFrame=H.Model->GetComponentTransform();
                const V Cover=SkinFrame.TransformPosition(Heel[Side]+BootYaw.RotateVector(Local));
                H.ShoeShade[Side]=FLinearColor(Cover.X,Cover.Y,Cover.Z,Width*SkinFrame.GetScale3D().Y);
                const V AxisWorld=SkinFrame.TransformVector(BootYaw.RotateVector(ToFree));
                const double AxisSq=AxisWorld.SizeSquared();
                if(AxisSq>UE_DOUBLE_SMALL_NUMBER)
                    H.ShoeAxis[Side]=FLinearColor(AxisWorld.X,AxisWorld.Y,AxisWorld.Z,1./AxisSq);
            }
        }
    }
    FClothShifts HemShade;
    if(Trail) HemShade.SetNumZeroed(D.HemSlots.Num());
    // Emptied clothes are laid out after skinning. Keep last frame's
    // surface so the velocity pass sees only the real motion of the cloth.
    TArray<V> Laid;
    if(H.Down&&H.Eaten>0.f&&WithHistory) Laid=H.Deformed;
    ParallelFor(TEXT("PedestrianSkin"),D.P.Num(),2048,[&](int i) {
        const V Previous=WithHistory?H.Deformed[i]:V::ZeroVector;
        const auto B=D.Bones[i], W=D.Weights[i];
        const uint8 Joint[]={B.R,B.G,B.B,B.A}, Weight[]={W.R,W.G,W.B,W.A};
        V Vertex=V::ZeroVector, Normal=V::ZeroVector;
        // Transport the original UV basis with the sleeve, head and
        // shoe. Reproject onto the live normal after the cloth bends.
        V Grain=V::ZeroVector;
        V Along=D.Tangents[i].TangentX;
        V Rest=Source[i],Shade=D.N[i];
        double Aperture=0.;
        if(Detailed&&Rest.Z>Outfit->Lip-.058&&Rest.X>.006&&Alarm>0.) {
            // Lower the chin about the ear. Taper into both cheeks and
            // keep the upper lip anchored below the nose.
            const double Width=FMath::Abs(Rest.Y-Outfit->Centre);
            const double Curl=FMath::SmoothStep(.006,.069,Rest.X)*FMath::SmoothStep(Outfit->Lip-.058,Outfit->Lip-.024,Rest.Z);
            const double Lip=Outfit->Lip+.002*FMath::SmoothStep(.0,.017,Width);
            const double Mouth=1.-FMath::SmoothStep(.011,.026,Width);
            const double Jaw=Alarm*Curl*(1.-FMath::SmoothStep(Lip-.005,Lip+.002,Rest.Z));
            const FQuat Drop(V::RightVector,.134*Jaw);
            const V Hinge(.002,0,Outfit->Lip+.014);
            Aperture=Mouth*Curl*Alarm*(1.-FMath::SmoothStep(.0003,.0036,FMath::Abs(Rest.Z-Lip)));
            Rest=Hinge+Drop.RotateVector(Rest-Hinge);
            Rest.X-=.0038*Aperture;
            Shade=Drop.RotateVector(Shade);
            Along=Drop.RotateVector(Along);
            const double Brow=FMath::Max(0.,1.-FMath::Square((Rest.Z-Outfit->Brow)/.017));
            Rest.Z+=Curl*(.0017*Rush+.0046*Flinch)*Brow*Brow*(1.-FMath::SmoothStep(.02,.044,Width));
        }
        if(Detailed&&Rest.Z<.462&&Rest.Z>.32&&(B.R==4||B.R==8)) {
            // Curl toward the palm across the first two rows of
            // knuckles. The thumb opposes the other four digits.
            const int Side=Rest.Y>0.;
            const double Sign=Side?1.:-1.;
            const double Thumb=FMath::SmoothStep(.423,.448,Rest.Z)*(1.-FMath::SmoothStep(.12,.143,Sign*Rest.Y));
            const double Fold=Grasp[Side]*(.93-3.*FMath::Clamp(Rest.X,-.039,.039));
            auto BendDigit=[&](V Pivot,double Amount) {
                const FQuat Arc(V::ForwardVector,Sign*Amount*Fold);
                Rest=Pivot+Arc.RotateVector(Rest-Pivot);
                Shade=Arc.RotateVector(Shade);
                Along=Arc.RotateVector(Along);
            };
            BendDigit(V(0.,Sign*.15,.412),-.65*(1.-FMath::SmoothStep(.393,.423,Rest.Z)));
            BendDigit(V(0.,Sign*.154,.446),-.89*(1.-FMath::SmoothStep(.417,.452,Rest.Z))*(1.-Thumb));
            BendDigit(V(0.,Sign*.144,.463),.45*Thumb);
        }
        // A small arm influence pulls on a sewn torso panel as the
        // arm swings. It cannot turn the panel around the elbow axis.
        // Transfer twist only as the sleeve takes over from the ribs.
        const int RibShare=!W.G?0:!B.R?W.R:!B.G?W.G:!B.B?W.B:!B.A?W.A:0;
        const double Sewn=RibShare?FMath::SmoothStep(0.,.5,RibShare/255.):0.;
        for(int k=0;k<4;k++) if(Weight[k]&&Joint[k]<10) {
            const int Arm=Joint[k];
            const bool Humerus=Arm==3||Arm==7;
            V At=Rest,Across=Shade,Thread=Along,Height=Up;
            if((Sewn>0.||(Humerus&&Rest.Z>Joints[4].Z))&&
               (FMath::Abs(Unroll[Arm])>1.e-8||FMath::Abs(CapTwist[Arm])>1.e-8)) {
                const double Length=Joints[3].Z-Joints[4].Z;
                const double U=Humerus?FMath::Clamp((Rest.Z-Joints[4].Z)/Length,0.,1.):0.;
                const V Offset=Rest-Joints[Arm];
                // Spread the change over one sleeve radius about the
                // socket. An axial gradient cannot flatten the section.
                constexpr double Span=SleeveRadius;
                const V Axis=SleeveAxis[Arm];
                const double C=FMath::Clamp(.5-(Axis|Offset)/Span,0.,1.);
                const FQuat Turn(Axis,Unroll[Arm]*FMath::Lerp(Sewn,1.,U*U*(3.-2.*U))+
                    CapTwist[Arm]*C*C*(3.-2.*C));
                // Carry the derivative of the cloth twist into the
                // weave and the inverse transpose into its normal.
                const V Around=Axis^Offset;
                const V Gradient=Up*(Unroll[Arm]*(1.-Sewn)*6.*U*(1.-U)/Length)-
                    Axis*(CapTwist[Arm]*6.*C*(1.-C)/Span);
                const V Inverse=Gradient/(1.+(Around|Gradient));
                At=Joints[Arm]+Turn.RotateVector(Offset);
                Across=Turn.RotateVector(Shade-Inverse*(Around|Shade));
                Thread=Turn.RotateVector(Along+Around*(Gradient|Along));
                Height=Turn.RotateVector(Up-Inverse*Around.Z);
            }
            Vertex+=Pose[Arm].TransformPosition(At)*Weight[k];
            Normal+=Pose[Arm].TransformVector(Across)*Weight[k];
            Grain+=Pose[Arm].TransformVector(Thread)*(Weight[k]/255.);
            if(Humerus&&!H.Down&&Detailed&&Rest.Z>Joints[Arm].Z-SleeveRadius&&FMath::Abs(Rest.Y)>.075) {
                // The back of the sleeve starts below the socket but can
                // rotate above the sewn cap. Use its actual rise in the
                // yoke frame. Leave the authored crown and lower arm free.
                const V Lift=CapUp[Arm==7];
                const double Z=Rest.Z-Joints[Arm].Z;
                const double Excess=(Pose[Arm].TransformVector(At-Joints[Arm])|Lift)-FMath::Max(Z,SleeveRadius);
                if(Excess<=0.) continue;
                const double Share=Hanging[Arm==7]*FMath::SmoothStep(.075,Joints[7].Y,FMath::Abs(Rest.Y));
                const double Seam=Z+SleeveRadius;
                const double Span=FMath::Sqrt(Seam*Seam+Excess*Excess);
                const double Gather=Seam*Excess/Span;
                constexpr double EaseBand=.5*SleeveRadius;
                const double Keep=EaseBand/FMath::Sqrt(EaseBand*EaseBand+Gather*Gather);
                Vertex-=Lift*(Weight[k]*Share*Gather*(1.-Keep));
                // Transport the weave and its normal through the same
                // two arcs. Both the rise and available cloth vary.
                const V Axis=Pose[Arm].TransformVector(Height);
                const double U=Seam/Span,Warp=Excess/Span;
                const V Gain=Z>SleeveRadius?Lift-Axis:Lift;
                const V Gradient=(Gain*(U*U*U)+Axis*(Warp*Warp*Warp))*(Share*(1.-Keep*Keep*Keep));
                Grain-=Lift*((Gradient|Pose[Arm].TransformVector(Thread))*Weight[k]/255.);
                const V Surface=Pose[Arm].TransformVector(Across);
                Normal+=(Gradient*(Lift|Surface)-Surface*(Gradient|Lift))*Weight[k];
            }
            // The untucked panel spans both thighs. Transfer the outer
            // cloth's leg weight to the pelvis, from the trouser surface
            // to the back of the jacket. The hem can still swing below.
            if(!H.Down&&Hem>0.&&(Joint[k]==1||Joint[k]==5)&&Rest.X<.02&&Rest.Z>Hem-.008) {
                // Wrap the rear support around the hip to the side pleat.
                // At the hip centre the trouser depth is .075. At the side
                // it is the distance from that socket to the trouser edge.
                const double Width=FMath::Abs(Rest.Y);
                const double Flank=FMath::Max(0.,Width-Joints[5].Y)*(.075/(TrouserEdge-Joints[5].Y))*
                    FMath::SmoothStep(-.02,.02,-Rest.X);
                const double Depth=FMath::Sqrt(Rest.X*Rest.X+Flank*Flank);
                // The low corner past the trouser edge is already loose.
                const double Overhang=FMath::Max(0.,Width-TrouserEdge);
                const double Drape=Weight[k]*FMath::SmoothStep(.075,.115,Depth)*
                    FMath::SmoothStep(Hem-.008,Hem+.001,Rest.Z+Overhang);
                const auto& Thigh=Pose[Joint[k]];
                Vertex+=(Pelvis.TransformPosition(Rest)-Thigh.TransformPosition(Rest))*Drape;
                Normal+=(Pelvis.TransformVector(Shade)-Thigh.TransformVector(Shade))*Drape;
                Grain+=(Pelvis.TransformVector(Along)-Thigh.TransformVector(Along))*(Drape/255.);
            }
            // The back shares rib motion with the shoulder blade. Beyond
            // the socket seam, carry the cap's whole rib share with it.
            if(!Joint[k]&&!H.Down&&Detailed&&Rest.Z>.655&&Rest.Z<.9) {
                const double Cap=SleeveCap(FMath::Abs(Rest.Y))*
                    FMath::SmoothStep(Joints[3].Z-.5*SleeveRadius,Joints[3].Z+.5*SleeveRadius,Rest.Z);
                const double Share=Weight[k]*FMath::Lerp(YokeShare(Rest),1.,Cap);
                if(Share==0.) continue;
                const auto& Back=Blade[Rest.Y>0.];
                Vertex+=(Back.TransformPosition(Rest)-Pose[0].TransformPosition(Rest))*Share;
                Normal+=(Back.TransformVector(Shade)-Pose[0].TransformVector(Shade))*Share;
                Grain+=(Back.TransformVector(Along)-Pose[0].TransformVector(Along))*(Share/255.);
            }
        }
        H.Deformed[i]=Vertex/255.;
        H.Normals[i]=Normal.GetSafeNormal();
        // Blending the two arm rotations draws the sleeve through the
        // point of the elbow. Restore the leading term of the lost radius
        // on the outside only. The inside of the bend can still gather.
        if(!H.Down&&W.G&&Rest.Z>.514&&Rest.Z<.74) {
            const int Arm=Rest.Y>0.?7:3;
            int UpperWeight=0,ForeWeight=0;
            for(int k=0;k<4;k++) {
                if(Joint[k]==Arm) UpperWeight+=Weight[k];
                if(Joint[k]==Arm+1) ForeWeight+=Weight[k];
            }
            if(UpperWeight&&ForeWeight) {
                // The half difference has length sin(half the bend).
                const V SleeveUp=Sewn>0.?FQuat(SleeveAxis[Arm],Unroll[Arm]*Sewn).RotateVector(Up):Up;
                const V Fold=(Pose[Arm+1].TransformVector(Up)-Pose[Arm].TransformVector(SleeveUp))*.5;
                const V Elbow=Pose[Arm+1].TransformPosition(Joints[Arm+1]);
                const double Outside=Fold|(H.Deformed[i]-Elbow);
                if(Outside>0.) {
                    const double Gain=2.*UpperWeight*ForeWeight/(255.*255.);
                    H.Deformed[i]+=Fold*(Outside*Gain);
                    Grain+=Fold*((Grain|Fold)*Gain);
                    // Inverse transpose of the same stretch.
                    V& N=H.Normals[i];
                    N=(N-Fold*((N|Fold)*Gain/(1.+Gain*Fold.SizeSquared()))).GetSafeNormal();
                }
            }
        }
        // A straight blend between a turning head and the chest
        // narrows the throat. Rotate each band about the same joint,
        // keeping the centre of every intermediate section attached.
        if(!H.Down&&Rest.Z>.74&&Rest.Z<.9) {
            double Head=0.,Chest=0.;
            for(int k=0;k<4;k++) {
                if(Joint[k]==9) Head+=Weight[k];
                if(Joint[k]==0) Chest+=Weight[k];
            }
            if(Head>0.&&Chest>0.&&Head+Chest==255.) {
                const double Alpha=Head/255.;
                const FQuat JointTurn=FQuat::Slerp(Pose[0].GetRotation(),Pose[9].GetRotation(),Alpha);
                const V Pivot=FMath::Lerp(Pose[0].TransformPosition(Joints[9]),
                    Pose[9].TransformPosition(Joints[9]),Alpha);
                H.Deformed[i]=Pivot+JointTurn.RotateVector(Rest-Joints[9]);
                H.Normals[i]=JointTurn.RotateVector(Shade);
                Grain=JointTurn.RotateVector(Along);
            } else if(Detailed&&Head>0.&&Head+Chest<255.&&FMath::Abs(Rest.Y)>.075) {
                // In the scans the head weights extend across the top
                // of both sleeves. Hand the outer share to the solved
                // collarbone, from the collar edge to the sleeve cap.
                const double Share=Head*SleeveCap(FMath::Abs(Rest.Y));
                const auto& Socket=Blade[Rest.Y>0.];
                H.Deformed[i]+=(Socket.TransformPosition(Rest)-Pose[9].TransformPosition(Rest))*(Share/255.);
                H.Normals[i]=(Normal+(Socket.TransformVector(Shade)-Pose[9].TransformVector(Shade))*Share).GetSafeNormal();
                Grain+=(Socket.TransformVector(Along)-Pose[9].TransformVector(Along))*(Share/255.);
            }
        }
        if(!H.Down&&Source[i].Z<.755) {
            double ChestWeight=0.;
            for(int k=0;k<4;k++) if(!Joint[k]) ChestWeight+=Weight[k]/255.;
            if(ChestWeight>0.) {
                // The spine bends above the belt. The cloth can still
                // turn with the hips around that moving centreline.
                const V X=Source[i],Axis=Up*X.Z;
                const double Bend=1.-FMath::SmoothStep(.456,.655,X.Z);
                // In both running takes the three spine joints each
                // carry a third of the hip-to-rib twist. Distribute it
                // from the pelvis to the upper ribs, above the belt.
                const double Waist=FMath::Clamp((.747-X.Z)/(.747-Belt),0.,1.);
                const V OffsetAt=Pelvis.TransformPosition(Axis)-Pose[0].TransformPosition(Axis);
                const V Spine=OffsetAt*Bend;
                const V Upper=Pose[0].TransformVector(X-Axis);
                const V Lower=Pelvis.TransformVector(X-Axis);
                const V Span=FMath::Lerp(Upper,Lower,Waist);
                const V Radial=Span.GetSafeNormal();
                const V Vertical=FMath::Lerp(Pose[0].TransformVector(Up),Pelvis.TransformVector(Up),Waist);
                // A positive chest turn carries the front toward +Y,
                // shortening its rising -Y diagonal. The back reverses.
                const double Band=4.*Waist*(1.-Waist);
                const double Facing=FMath::Clamp(X.X*15.,-1.,1.);
                const double BiasRate=-FMath::Sign(Shear)*FStreetOutfit::FoldBias;
                const double Amplitude=FoldDepth*Band*FMath::Abs(Shear);
                double Crest,Slope;
                FMath::SinCos(&Crest,&Slope,(X.Z-.554)*FStreetOutfit::FoldRise+BiasRate*X.Y*Facing);
                const double Radius=Upper.Size();
                const V Edge=Radial*(Radius+Amplitude*Crest);
                H.Deformed[i]+=(Spine+Edge-Upper)*ChestWeight;
                const V N=Pose[0].TransformVector(D.N[i]);
                const V Warp=Pose[0].TransformVector(Along);
                V ShiftN=FMath::Lerp(N,Pelvis.TransformVector(D.N[i]),Waist);
                V ShiftT=FMath::Lerp(Warp,Pelvis.TransformVector(Along),Waist);
                if(X.Z>.456&&X.Z<.747&&!Radial.IsZero()) {
                    // The centre bends below the ribs while the material
                    // turns from the belt to the yoke on a different span.
                    // Carry both local UV directions through that same map.
                    const double T=FMath::Clamp((X.Z-.456)/.199,0.,1.);
                    const V AxisSlope=FMath::Lerp(Pose[0].TransformVector(Up),Pelvis.TransformVector(Up),Bend)
                        -OffsetAt*(6.*T*(1.-T)/.199);
                    const V TurnRate=X.Z>Belt?(Upper-Lower)/(.747-Belt):V::ZeroVector;
                    const double Taper=X.Z>Belt?FoldDepth*FMath::Abs(Shear)*4.*(2.*Waist-1.)/(.747-Belt):0.;
                    const V PhaseGrade(FMath::Abs(Facing)<1.?15.*BiasRate*X.Y:0.,BiasRate*Facing,FStreetOutfit::FoldRise);
                    const V RadiusGrade=(X-Axis)/Radius+PhaseGrade*(Amplitude*Slope)+Up*(Taper*Crest);
                    const double ScaleEdge=(Radius+Amplitude*Crest)/Span.Size();
                    auto CarryThread=[&](V Thread,V Blended) {
                        const V DeltaSpan=Blended+(TurnRate-Vertical)*Thread.Z;
                        return AxisSlope*Thread.Z+Radial*(RadiusGrade|Thread)
                            +V::VectorPlaneProject(DeltaSpan,Radial)*ScaleEdge;
                    };
                    const V Across=D.N[i]^Along;
                    ShiftT=CarryThread(Along,ShiftT);
                    const V ShiftB=CarryThread(Across,FMath::Lerp(Pose[0].TransformVector(Across),Pelvis.TransformVector(Across),Waist));
                    ShiftN=(ShiftT^ShiftB).GetSafeNormal(1.e-12,ShiftN);
                }
                Grain+=(ShiftT-Warp)*ChestWeight;
                H.Normals[i]=(H.Normals[i]+ChestWeight*(ShiftN-N)).GetSafeNormal();
                if(Trail&&Slack>0.&&LooseBack(D.P[i])) {
                    // Let the cloth slide along or lift off the back,
                    // never drive it inward. Fade before every seam.
                    const double Free=ChestWeight*FMath::SmoothStep(.075,.092,-X.X)*
                        (1.-YokeShare(X))*(1.-FMath::SmoothStep(.075,Joints[7].Y,FMath::Abs(X.Y)))*
                        FMath::SmoothStep(.57,.655,X.Z)*(1.-FMath::SmoothStep(.655,.747,X.Z));
                    const double U=(D.P[i].Y-Joints[3].Y)/(Joints[7].Y-Joints[3].Y);
                    const V Drift=FMath::Lerp(CoatSlip[0],CoatSlip[1],U);
                    const V Slip=Drift*(Slack/FMath::Sqrt(Slack*Slack+Drift.SizeSquared()));
                    // A step down moves the yoke along the back. Keep both
                    // tangent directions within the same fabric allowance.
                    const V Shift=(Slip-Radial*FMath::Min(0.,Slip|Radial))*Free;
                    H.Deformed[i]+=Shift;
                    HemShade[D.HemSlots.FindChecked(i).X].Shift=Shift;
                }
                if(Trail&&X.Z<Belt&&X.Z>Hem-.008&&X.X<-.092) {
                    // The loose panel hangs behind the trouser line at
                    // -.092. A descending belt lets the hem swing up and
                    // back. Keep only the outward arc and lateral travel.
                    const double Loose=FMath::SmoothStep(.092,.106,-X.X)*
                        FMath::SmoothStep(Hem-.008,Hem+.001,X.Z)*(1.-FMath::SmoothStep(Hem+.013,Belt,X.Z));
                    const V Front=Pelvis.TransformVector(V::ForwardVector);
                    const V Drop=(X.Z-Belt)*Vertical+(X.X+.092)*Front;
                    const V Lateral=Vertical^Front;
                    const V Outward=(Lateral^Drop).GetSafeNormal();
                    const V Offset=FrameTurn.RotateVector(Previous)-H.Deformed[i]+WaistStep+Up*GradeLag;
                    // The pleat can swing only as far as the free fabric
                    // behind the trouser line. Project its rest length
                    // onto the swing so a hard turn cannot invert the seam.
                    const double RearPleat=-X.X-.092;
                    // Previous already contains the tapered displacement.
                    // Solve the return implicitly with compliance proportional
                    // to the free cloth. A sewn point has no travel.
                    const double Retain=Loose/(Loose+Rate*SkinDt);
                    const double Hang=-Loose*(Front|Outward)*PleatArc(RearPleat,RearSwing);
                    const double Rise=FMath::Lerp(Hang,Offset|Outward,Retain);
                    const V Lag=Lateral*(Loose*PleatArc(RearPleat,H.HemSwing.X))+Outward*FMath::Max(.0,Rise);
                    const FQuat Swing=FQuat::FindBetweenVectors(Drop,Drop+Lag);
                    const V Shift=Swing.RotateVector(Drop)-Drop;
                    H.Deformed[i]+=Shift;
                    if(const auto* Slot=D.HemSlots.Find(i)) HemShade[Slot->X].Shift=Shift;
                    else {
                        H.Normals[i]=Swing.RotateVector(H.Normals[i]);
                        Grain=Swing.RotateVector(Grain);
                    }
                } else if(Trail&&D.P[i].Z<Belt&&D.P[i].Z>Hem-.008&&SidePleat(D,i)&&SideSwing*D.P[i].Y>0.) {
                    // Carry the same swinging panel around the hips. The
                    // trailing edge can lift out along its hanging arc,
                    // while the returning edge rests on the trousers.
                    const V Cut=D.P[i];
                    const double FreeLength=FMath::Abs(Cut.Y)-TrouserEdge;
                    const double Loose=FMath::SmoothStep(.0,.014,FreeLength)*FMath::SmoothStep(-.02,.02,-Cut.X)*
                        FMath::SmoothStep(Hem-.008,Hem+.001,Cut.Z)*(1.-FMath::SmoothStep(Hem+.013,Belt,Cut.Z));
                    const V Drop=Pelvis.TransformVector(V(0.,FMath::Sign(Cut.Y)*FreeLength,Cut.Z-Belt));
                    const V Front=Pelvis.TransformVector(V::ForwardVector);
                    const V Across=(Front^Drop).GetSafeNormal();
                    // A turning belt sweeps the raised edge fore and aft.
                    // Keep the previous cloth position in the moving waist
                    // frame with the same return as the rear pleat.
                    const V Offset=FrameTurn.RotateVector(Previous)-H.Deformed[i]+WaistStep+Up*GradeLag;
                    const double Retain=Loose/(Loose+Rate*SkinDt);
                    const double Cosine=FreeLength/FMath::Sqrt(FreeLength*FreeLength+SideSwing*SideSwing);
                    const double Open=Loose*SideSwing*Cosine;
                    // Project the opening onto the remaining fold depth.
                    // Side and fore travel together fit in the free length.
                    const double Slip=FMath::Abs(Open)*Cosine;
                    const V Lag=Across*Open+Front*FMath::Clamp(Retain*(Offset|Front),-Slip,Slip);
                    const V Shift=FQuat::FindBetweenVectors(Drop,Drop+Lag).RotateVector(Drop)-Drop;
                    H.Deformed[i]+=Shift;
                    HemShade[D.HemSlots.FindChecked(i).X].Shift=Shift;
                }
            }
        }
        // The wrist sits just below the cuff. Leave the sleeve and
        // elbow intact while the palm and knuckles turn as a unit.
        if(!H.Down&&Source[i].Z<.514&&Source[i].Z>.33) {
            const int Side=Source[i].Y>0.;
            const int Arm=4+4*Side;
            double Mix=0.;
            for(int k=0;k<4;k++) if(Joint[k]==Arm) Mix+=Weight[k]/255.;
            if(Mix>0.) {
                const V Pivot=Pose[Arm].TransformPosition(V(0.,Joints[Arm].Y,.488));
                const double Wrist=Mix*(1.-FMath::SmoothStep(.469,.514,Source[i].Z));
                const FQuat Turn=FQuat::Slerp(FQuat::Identity,H.Palms[Side],Wrist);
                H.Deformed[i]=Pivot+Turn.RotateVector(H.Deformed[i]-Pivot);
                H.Normals[i]=Turn.RotateVector(H.Normals[i]);
                Grain=Turn.RotateVector(Grain);
            }
        }
        if(!H.Down&&Source[i].Z<.127) {
            // The scans share a shin and shoe weight. Articulate the
            // sole about its ankle without adding another ragdoll link.
            const int Side=Source[i].Y>0.?1:0;
            const FQuat& Pitch=SoleTurn[Side];
            // The solved ankle is .052 of standing height above the
            // sole. Rotate the boot about that joint, including its yaw.
            const V Sole=Heel[Side]+Pitch.RotateVector(Source[i]-BootOrigin[Side]);
            const double Blend=1.-FMath::SmoothStep(.061,.127,Source[i].Z);
            H.Deformed[i]=FMath::Lerp(H.Deformed[i],Sole,Blend);
            H.Normals[i]=FMath::Lerp(H.Normals[i],Pitch.RotateVector(D.N[i]),Blend).GetSafeNormal();
            Grain=FMath::Lerp(Grain,Pitch.RotateVector(Along),Blend);
        }
        Grain=V::VectorPlaneProject(Grain,H.Normals[i]).GetSafeNormal();
        if(Grain.IsZero()) {
            V Across;
            H.Normals[i].FindBestAxisVectors(Grain,Across);
        }
        H.ClothTangents[i]=FProcMeshTangent(Grain,D.Tangents[i].bFlipTangentY);
        // The primitive's prior transform handles travel. Supply only
        // motion inside the animated mesh to the velocity pass.
        const V Delta=WithHistory?Previous-H.Deformed[i]:V::ZeroVector;
        H.PreviousXY[i]=FVector2D(Delta.X,Delta.Y);
        H.PreviousZ[i]=FVector2D(Delta.Z,Aperture);
    });
    if(!HemShade.IsEmpty()) ShadeCloth(D,H,HemShade);
    if(!H.Down&&H.Damaged.IsEmpty()&&!D.YokeSlots.IsEmpty()) {
        HemShade.Reset();
        HemShade.SetNumZeroed(D.YokeSlots.Num());
        ShadeCloth(D,H,HemShade,&Pose[0]);
    }
    bool Refill=false;
    if(H.Down&&H.Eaten>0.f) {
        if(H.EmptiedFor!=H.Eaten) {EmptyMap(H,D);Refill=true;}
        // Once the body is gone and its bones are pinned, lay the garment
        // once and keep it. Skinning stops soon after, so there is no cost.
        const bool Pinned=H.Bones.Num()==10&&!H.Bones[0]->IsSimulatingPhysics();
        if(H.FleshLeft()>.01f) {H.Drape.Reset();H.DrapeFrom.Reset();}
        else if(Pinned&&H.Drape.Num()!=H.Deformed.Num()) {DrapeClothes(H,D);H.DrapeAt=Now;}
        if(H.Drape.Num()==H.Deformed.Num()) H.Deformed=H.Drape;
        else EmptyClothes(H,D,Pose);
        ClothNormals(H,D);
        for(int32 i=0;i<H.Deformed.Num();++i) {
            const V Delta=Laid.Num()==H.Deformed.Num()?Laid[i]-H.Deformed[i]:V::ZeroVector;
            H.PreviousXY[i]=FVector2D(Delta.X,Delta.Y);
            H.PreviousZ[i].X=Delta.Z;
        }
    }
    const bool Soaked=H.Down&&(!H.Cuts.IsEmpty()||H.Eaten>0.f);
    if(Soaked&&(Refill||H.SoakedCuts!=H.Cuts.Num()||H.Soak.Num()!=D.P.Num())) SoakMap(H,D);
    // Tucked skin shows as the turned edge of the hem: the fabric's own
    // texture, blood and grain, taken from the cloth vertex above it.
    TArray<FVector2D> HemUV;
    if(H.Drape.Num()==H.Deformed.Num()) {
        const bool JustLaid=H.DrapeAt==Now;
        if(JustLaid) HemUV=D.UV;
        for(int32 i=0;i<H.Drape.Num();++i) if(const int32 From=H.DrapeFrom[i];From!=i) {
            if(H.Soak.Num()==H.Drape.Num()) H.Soak[i]=H.Soak[From];
            H.ClothTangents[i]=H.ClothTangents[From];
            if(JustLaid&&HemUV.IsValidIndex(From)) HemUV[i]=D.UV[From];
        }
    }
    H.Model->UpdateMeshSection(0,H.Deformed,H.Normals,HemUV,{},H.PreviousXY,H.PreviousZ,Soaked?H.Soak:TArray<FColor>(),H.ClothTangents);
    if(H.Down) AnimateCut(H,D);
}
}


void FScan::BindHem(double Hem)
{
    // Match only smooth copies. A crease or a separate UV island keeps
    // its original normal or tangent, respectively.
    auto Bind=[&](auto& Slots,auto& Faces,auto Select) {
        for(int i=0;i<P.Num();++i) if(Select(i)) {
            const int Slot=Slots.Num();
            int Shared=Slot;
            for(const auto& Other:Slots) if(P[Other.Key]==P[i]&&N[Other.Key]==N[i]) {
                Shared=Other.Value.Y;
                break;
            }
            Slots.Add(i,FIntPoint(Slot,Shared));
        }
        for(int i=0;i<Index.Num();i+=3)
            if(Slots.Contains(Index[i])||Slots.Contains(Index[i+1])||Slots.Contains(Index[i+2])) Faces.Add(i);
    };
    Bind(HemSlots,HemFaces,[&](int i) {
        return (P[i].Z>Hem-.008&&P[i].Z<.531&&(P[i].X<-.092||SidePleat(*this,i)))||LooseBack(P[i]);
    });
    Bind(YokeSlots,YokeFaces,[&](int i) {
        if(P[i].Z<.747||YokeShare(P[i])<=0.) return false;
        const auto B=Bones[i],W=Weights[i];
        auto Carries=[&](int Joint) {
            return (B.R==Joint&&W.R)||(B.G==Joint&&W.G)||(B.B==Joint&&W.B)||(B.A==Joint&&W.A);
        };
        return Carries(0)&&(Carries(3)||Carries(7));
    });
}

// Each scan has a different arm spread. Fit the original sleeve and
// hand to the collision skeleton once, before animation or ragdoll.
// Preserve the scan's surface and the blend at each joint.
void FScan::PreparePedestrian()
{
    PedestrianPoints=P.Num();
    for(int Arm:{3,7}) {
        auto Weight=[&](int i,int Joint) {
            const auto B=Bones[i],W=Weights[i];
            return ((B.R==Joint?W.R:0)+(B.G==Joint?W.G:0)+
                (B.B==Joint?W.B:0)+(B.A==Joint?W.A:0))/255.;
        };
        auto CenterAt=[&](double Z) {
            V Sum=V::ZeroVector;
            double Total=0.;
            for(int i=0;i<P.Num();i++) {
                const double W=Weight(i,Arm)+Weight(i,Arm+1);
                if(W<.65||FMath::Abs(P[i].Z-Z)>.023) continue;
                Sum+=P[i]*W;
                Total+=W;
            }
            check(Total>0.);
            return Sum/Total;
        };
        // Keep the original shoulder and elbow spread. Pulling a
        // padded sleeve in at the shoulder folds the armpit over.
        const V Elbow=CenterAt(Joints[Arm+1].Z),Hand=CenterAt(.46);
        const FQuat Align=FQuat::FindBetweenVectors(Hand-Elbow,TipOf(Arm+1)-Elbow);
        for(int i=0;i<P.Num();i++) {
            const double Mix=Weight(i,Arm+1);
            if(Mix<=0.) continue;
            const FQuat Bend=FQuat::Slerp(FQuat::Identity,Align,Mix);
            P[i]=Elbow+Bend.RotateVector(P[i]-Elbow);
            N[i]=Bend.RotateVector(N[i]);
        }
    }

    // The lowest point moves forward over the toe cap as a shoe tips.
    // Measure its distance below the ankle at each pitch. For rolling
    // contact without sliding, dX / dPitch is that distance. Integrate
    // in both directions from the flat sole, including the heel strike.
    for(int Side=0;Side<2;Side++) {
        // Use the same ankle frame as the rigid boot in Deform.
        Outsole[Side].Init();
        for(const V& Point:P) if(Point.Z<.036&&int(Point.Y>0.)==Side)
            Outsole[Side]+=Point-TipOf(2+Side*4);
        auto& Path=ShoeRoll[Side];
        Path.SetNumZeroed(HeelSteps+1+ToeSteps);
        for(int i=0;i<Path.Num();i++) {
            double Sine,Cosine;
            FMath::SinCos(&Sine,&Cosine,(i-HeelSteps)*ShoeIncrement);
            for(const V& Point:P) if(Point.Z<.061&&int(Point.Y>0.)==Side)
                Path[i].Y=FMath::Max(Path[i].Y,Point.X*Sine+(BootPivot-Point.Z)*Cosine);
        }
        for(int Step:{-1,1})
            for(int i=HeelSteps+Step;Path.IsValidIndex(i);i+=Step)
                Path[i].X=Path[i-Step].X+Step*ShoeIncrement*(Path[i].Y+Path[i-Step].Y)*.5;
        for(auto& Point:Path) Point.Y-=BootPivot;
    }
}

FVector2D FScan::AnkleLift(int Side,double Angle) const
{
    const auto& Path=ShoeRoll[Side];
    const double At=FMath::Clamp(HeelSteps+Angle/ShoeIncrement,.0,double(Path.Num()-1));
    const int Sample=FMath::Min(Path.Num()-2,FMath::FloorToInt(At));
    return FMath::Lerp(Path[Sample],Path[Sample+1],At-Sample);
}

// The chest turns and pitches under the head during the recoil.
// The neck balances a change in drive as the chest leans into it.
// The recorded stride and flinch stay live. A visible threat takes
// over the same offset without a second delay.
double FPedestrian::NeckTilt(V Level,double Motion,double Focus,bool Watching,bool SeesHunter,double Dt,double CounterLean)
{
    double Offset=CounterLean;
    if((Watching||SeesHunter)&&Focus>0.) {
        const V Ray=Danger-Last-Up*SightHeight;
        const double Declination=FMath::Atan2(-Ray.Z,FMath::Max(110.,Ray.Size2D()));
        const double Local=Declination+FMath::Atan2(Level.Z,Level.Size2D());
        Offset=FMath::Lerp(CounterLean,FMath::Clamp(Local,-.32,.29)-Motion,Focus);
    }
    LookOffset=HasPose?FMath::Lerp(Offset,LookOffset,FMath::Exp(-11.*Dt)):Offset;
    return FMath::Clamp(Motion+LookOffset,-.32,.29);
}

static FTransform WalkingHead(const FTransform& Chest,FQuat Look,double NeckPitch,V NeckShift)
{
    const FQuat Pitch(V::RightVector,NeckPitch);
    // Yaw around a leaning spine lifts one eye and lowers the other.
    // Counter that twist about the solved sightline, keeping the bank
    // from the stride or a real blow. Limit the roll like neck flexion.
    auto Bank=[](FQuat Frame) {
        return FMath::Atan2(Frame.GetRightVector().Z,Frame.GetUpVector().Z);
    };
    const FQuat Forward=Chest.GetRotation()*Pitch;
    const FQuat Turned=Chest.GetRotation()*Look*Pitch;
    const double Roll=FMath::UnwindRadians(Bank(Forward)-Bank(Turned));
    const FQuat Nod=Look*Pitch*FQuat(V::ForwardVector,FMath::Clamp(Roll,-.29,.29));
    return FTransform(Nod,Joints[9]+NeckShift-Nod.RotateVector(Joints[9]))*Chest;
}

static double ShoeHeading(double OldYaw,double Target,double Dt,bool Locked)
{
    const double Delta=FMath::FindDeltaAngleDegrees(OldYaw,Target);
    const double TwistLimit=Locked?43.:0.;
    return FMath::FixedTurn(OldYaw,Target,
        FMath::Min(Dt*604.,FMath::Max(0.,FMath::Abs(Delta)-TwistLimit)));
}

static V SolePivot(const FScan& Scan,int Side,double Roll,double Rock,double OldYaw,double Yaw)
{
    const double Arm=Rock+SoleStation(Scan,Side,Roll);
    return (Rot(0,OldYaw,0).Vector()-Rot(0,Yaw,0).Vector())*(Arm*PedestrianHeight);
}

FVector2D FPedestrian::TurnShoe(const FScan& Scan,int Side,double Target,double Dt,bool WasLocked)
{
    const double OldYaw=FootYaw[Side];
    FootYaw[Side]=ShoeHeading(OldYaw,Target,Dt,Soles[Side].Support.IsValid());
    const double Roll=FootPitch[Side];
    const FVector2D Lift=Scan.AnkleLift(Side,Roll);
    auto& Hold=Soles[Side];
    if(WasLocked&&Hold.Support.IsValid()&&OldYaw!=FootYaw[Side]) {
        Plants[Side]+=SolePivot(Scan,Side,Roll,Lift.X,OldYaw,FootYaw[Side]);
        Hold.Local=Hold.Support->GetComponentTransform().InverseTransformPosition(Plants[Side]);
    }
    return Lift;
}

// Shift the hips toward the shoe bearing the turn. At rest an instant
// change of heading should not move the pelvis a boot width in one tick.
// The full lateral reach starts with the same traction as a walking step.
double FPedestrian::LoadPivot(double Demand,double Left,double Right,double Traction,float Dt)
{
    if(!HasPose) {
        PivotShift=PivotVelocity=0.;
        return 0.;
    }
    const int Side=Demand>0.;
    const double Seat=Side?FMath::Max(0.,Right):FMath::Min(0.,Left);
    const bool Bearing=Soles[Side].Support.IsValid()&&!Hiding&&!Falling&&Stumble<=0.;
    const double Aim=Bearing?FMath::Clamp(Demand*PivotReach,FMath::Min(0.,Seat),FMath::Max(0.,Seat)):0.;
    if(Aim!=0.||PivotShift!=0.||PivotVelocity!=0.) {
        const double Span=FMath::Max(PivotReach,FMath::Abs(PivotShift-Aim));
        const double Frequency=FMath::Sqrt(FMath::Max(0.,Traction)/(Span*PedestrianHeight))/(2.*PI);
        FMath::SpringDamper(PivotShift,PivotVelocity,Aim,0.,Dt,float(Frequency),1.f);
        if(Aim==0.&&FMath::Abs(PivotShift)+FMath::Abs(PivotVelocity)<1.e-7) PivotShift=PivotVelocity=0.;
    }
    return PivotShift;
}

// Stride keeps the support point fixed and lowers the pelvis when a
// planted shoe would otherwise be unreachable. The bend pole stays out
// in front of this knee as the runner turns or steps onto a loose chunk.
double FPedestrian::HipLimit(int Side,V Foot,V Shift)
{
    const int J=1+4*Side;
    const V Hip=Joints[J]+Flat(Shift);
    const double Leg=V::Dist(Joints[J],Joints[J+1])+V::Dist(Joints[J+1],TipOf(J+1));
    const double Across=FMath::Square(Leg-.002)-V::DistSquared2D(Hip,Foot);
    return Foot.Z-Hip.Z+FMath::Sqrt(FMath::Max(0.,Across));
}

void FPedestrian::FitLeg(int Side,V Foot,V Shift,V Pole)
{
    const int J=1+4*Side;
    const V Hip=Joints[J]+Shift;
    const V Upper=Joints[J+1]-Joints[J],Lower=TipOf(J+1)-Joints[J+1];
    const FLegBend Bend(Hip,Foot,Upper,Lower,Pole);
    const V Knee=Bend.Knee,Ankle=Bend.Ankle;
    auto Orient=[&](int Bone,V Base,V Rest,V Aim) {
        const FQuat Rotation=FQuat::FindBetweenNormals(Rest.GetSafeNormal(),Aim.GetSafeNormal());
        Bind[Bone]=FTransform(Rotation,Base-Rotation.RotateVector(Joints[Bone]));
    };
    Orient(J,Hip,Upper,Knee-Hip);
    Orient(J+1,Knee,Lower,Ankle-Knee);
}

double FPedestrian::FootError(int Side,V Target) const
{
    const int J=2+Side*4;
    return V::Dist(Bind[J].TransformPosition(TipOf(J)),Target);
}

// The root capsule translates with the runner. Sweep each material
// point relative to it, including a fast stroke with both ends clear.
// Only the closing part of travel transfers a normal impulse.
double FPedestrian::Crossing(V A,V B,double Radius,double Stem,V& Out,double& TimeOfHit)
{
    const V Travel=B-A;
    if(Travel.IsNearlyZero()) return 0.;
    const V Cap=Up*Stem;
    V Corner,Axis;
    FMath::SegmentDistToSegmentSafe(A,B,-Cap,Cap,Corner,Axis);
    if(V::DistSquared(Corner,Axis)>=Radius*Radius) return 0.;
    auto Offset=[&](V At){return At-Up*FMath::Clamp(At.Z,-Stem,Stem);};
    double Lo=0.,Hi=FMath::Clamp(((Corner-A)|Travel)/Travel.SizeSquared(),0.,1.);
    if(Offset(A).SizeSquared()<=Radius*Radius) Hi=0.;
    else for(int i=0;i<12;++i) {
        const double Mid=.5*(Lo+Hi);
        if(Offset(A+Travel*Mid).SizeSquared()>Radius*Radius) Lo=Mid;
        else Hi=Mid;
    }
    TimeOfHit=Hi;
    Out=Offset(A+Travel*Hi).GetSafeNormal();
    return FMath::Max(.0,-(Travel|Out));
}

void FStreet::StepOnCrowd(FCreature& G,const FScan& D,const FTransform& Before,
                          const FProcMeshSection& Last,const FBox& Path,float Dt)
{
    const auto& Now=G.Hide->GetComponentTransform();
    for(auto& H:Crowd) {
        if(H.Down||H.Escaped||!H.Body||!H.HasPose) continue;
        const FBox Bounds=H.Body->Bounds.GetBox();
        if(!Path.Intersect(Bounds+Bounds.ShiftBy(-H.WalkStep))) continue;
        const V Centre=H.Body->GetComponentLocation();
        const double Radius=H.Body->GetScaledCapsuleRadius();
        const double Stem=H.Body->GetScaledCapsuleHalfHeight_WithoutHemisphere();
        const double Mass=G.PhysicalMass()*.25;
        const double Share=Mass/(Mass+64.-H.LostKg());
        double Speed=0.;
        V Hit=V::ZeroVector,Normal=V::ZeroVector;
        int Leg=INDEX_NONE;
        // The detached paw now carries its own mass and contacts.
        // Its old sole indices on the live mesh are wound tissue.
        for(int i=0;i<4;i++) if(!(G.Severed&(1<<i))) for(int Id:D.Soles[i]) {
            const V A=Before.TransformPosition(Last.ProcVertexBuffer[Id].Position)+H.WalkStep-Centre;
            const V B=Now.TransformPosition(G.Pose[Id])-Centre;
            // Keep the vertex and capsule in the same moving frame.
            if(!FBox(A.ComponentMin(B)+Centre,A.ComponentMax(B)+Centre).Intersect(Bounds)) continue;
            V Out;
            double T;
            const double Transfer=Share*FPedestrian::Crossing(A,B,Radius,Stem,Out,T)/Dt;
            if(Transfer<=Speed) continue;
            // The stroke is still free of the skin pressure solve. Stop
            // it at intervening glass, walls and other solid receivers.
            const V Start=Centre-H.WalkStep+A;
            const V Contact=Centre-H.WalkStep*(1.-T)+FMath::Lerp(A,B,T);
            if(Trace(Start,Contact,0.,G.Body,H.Body).bBlockingHit) continue;
            Speed=Transfer;
            Normal=-Out;
            Leg=i;
            Hit=Contact;
        }
        if(Leg==INDEX_NONE) continue;
        if(Speed<Tune.KnockdownSpeed) {
            const double Side=((Hit-Centre)|(Up^H.Heading))>=0.?1.:-1.;
            CheckShoulder(H,Normal,Speed,Side,Wet,Hit,false);
            continue;
        }
        // The entire mass present at impact receives one blow, even
        // when part of that momentum leaves in a separate fragment.
        const double HitKg=64.-H.LostKg();
        const V Force=Normal*Speed;
        Injure(H,Force,Hit,EKick::Transferred);
        G.Body->AddImpulseAtLocation(-Force*HitKg,Hit);
        // This happens after the frame's receiver read. The new
        // bones already have a pose for the next physical stroke.
        FPhysicsCommand::ExecuteRead(World->GetPhysicsScene(),[&]() {
            for(auto* Bone:H.Bones)
                RigidReceivers.FindChecked(Bone).ReadLocked(Bone->BodyInstance,Frame);
        });
        if(Review) UE_LOG(LogTemp,Display,TEXT("Foot contact %.3f leg %d pedestrian %d transfer %s recoil %.1f at %s"),
            Time,Leg,int(&H-Crowd.GetData()),*Force.ToCompactString(),Speed*HitKg,*Hit.ToCompactString());
    }
}

void FStreet::Ragdoll(FPedestrian& H,V Kick)
{
    H.Down=true;
    H.AtImpact=H.Bind;
    SplitFabric(H,LoadScan(H.Id)[0]);
    H.Model->SetMaterial(1,Surface(TEXT("wound")));
    H.Model->SetVisibility(true);
    UE_LOG(LogTemp,Display,TEXT("Ragdoll at %s with impulse speed %.1f"),*H.Last.ToCompactString(),Kick.Size());
    H.Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    auto FrameOf=H.Model->GetComponentTransform();
    // Drive the original ten scan weights from the same world-space bodies that collide with the street.
    for(int i=0;i<10;i++) {
        FTransform Joint=H.Bind[i]*FrameOf;
        V Pivot=Joint.TransformPosition(Joints[i]);
        V End=Joint.TransformPosition(TipOf(i));
        auto* Bone=Component<UCapsuleComponent>();
        Bone->SetCapsuleSize(!i?15:i==9?11:6,FMath::Max(12.,V::Dist(Pivot,End)*.5));
        Bone->SetWorldLocationAndRotation((Pivot+End)*.5,FRotationMatrix::MakeFromZ(End-Pivot).ToQuat());
        Solid(Bone,true,H.BoneMass(i));
        Bone->SetCollisionResponseToChannel(ECC_Camera,ECR_Ignore);
        H.Bones.Add(Bone);
        H.Bind[i]=Joint.GetRelativeTransform(Bone->GetComponentTransform());
        if(i) {
            auto* Link=Component<UPhysicsConstraintComponent>();
            // The local Y axis is the flexion hinge. Keep the angular
            // reference aligned to the pose at the instant of impact.
            Link->SetWorldLocationAndRotation(Pivot,Joint.GetRotation());
            Link->SetDisableCollision(true);
            const bool Hinge=i%4==2||i%4==0;
            Link->SetAngularSwing1Limit(ACM_Limited,Hinge?7:i==9?34:65);
            Link->SetAngularSwing2Limit(ACM_Limited,Hinge?71:i==9?32:55);
            Link->SetAngularTwistLimit(ACM_Limited,Hinge?8:26);
            Link->SetConstrainedComponents(Bone,NAME_None,H.Bones[Parents[i]],NAME_None);
        }
        if(H.HasPose) {
            Bone->SetPhysicsLinearVelocity(H.JointSpeed[i]);
            Bone->SetPhysicsAngularVelocityInRadians(H.Spin[i]);
        }
    }
    if(Review&&H.HasPose&&Kick.IsNearlyZero()) {
        V Before=V::ZeroVector,After=V::ZeroVector;
        for(int i=0;i<10;i++) {
            Before+=H.JointSpeed[i]*H.BoneMass(i);
            After+=H.Bones[i]->GetPhysicsLinearVelocity()*H.BoneMass(i);
        }
        UE_LOG(LogTemp,Display,TEXT("Falling transfer %.3f speed %.1f change %.2f cm/s"),
            Time,Before.Size()/(64.-H.LostKg()),(Before-After).Size()/(64.-H.LostKg()));
    }
    // Give each bone its share of the incoming momentum. Concentrate
    // at most one extra bone's share at the contact, so hitting a hand
    // never launches it at five times the speed of the striking foot.
    if(!Kick.IsNearlyZero()) {
        int Nearest=0;
        for(int i=1;i<10;i++)
            if(V::DistSquared(H.TearCenter,Joints[i])<V::DistSquared(H.TearCenter,Joints[Nearest])) Nearest=i;
        V Contact=(H.AtImpact[Nearest]*FrameOf).TransformPosition(H.TearCenter);
        const double LocalKg=H.BoneMass(Nearest);
        const V Carry=Kick*(1.-LocalKg/(64.-H.LostKg()));
        for(int i=0;i<H.Bones.Num();++i) H.Bones[i]->AddImpulse(Carry*H.BoneMass(i));
        H.Bones[Nearest]->AddImpulseAtLocation(Kick*LocalKg,Contact);
    }
}
void FStreet::Injure(FPedestrian& H,V Force,TOptional<V> Contact,EKick Delivery)
{
    if(H.Escaped) return;
    // A physical contact already specifies the velocity transferred
    // along the normal. A blast or fall supplies the incoming speed.
    V Kick=Delivery==EKick::Transferred?Force:Force.GetClampedToMaxSize(1620)*.67+Up*FMath::Min(206.,Force.Size()*.16);
    // A missed step or an incoming wave can take the feet out without
    // opening a wound. The bones can still strike the street afterwards.
    if(!Contact.IsSet()) {
        if(!H.Down) Ragdoll(H,Kick);
        return;
    }
    const V Hit=Contact.GetValue();
    const float Left=FMath::Max(0.f,18.f-H.LostKg());
    const double Speed=Force.Size();
    const float Kg=FMath::Min(Left,float(FMath::Max(.0,Speed*Speed-FMath::Square(double(Tune.InjurySpeed)))*.000014));
    const bool Tear=Kg>.37f&&H.Cuts.Num()<6;
    if(H.Down&&!Tear) return;
    const auto& Scan=LoadScan(H.Id)[0];
    H.TearCenter=Scan.P[NearestSurface(H,Scan,Hit)];
    V FragmentVelocity=V::ZeroVector;
    if(Tear) {
        H.Cuts.Add({H.TearCenter,Kg});
        H.BloodAge=0.f;
        FragmentVelocity=Force.GetClampedToMaxSize(1620.)*.23+Up*276;
        if(Delivery==EKick::Transferred) {
            // BoneMass distributes the loss over all ten joints in
            // proportion. Carry the lost share of their prior motion.
            // Charge the ejection relative to the measured transfer
            // against the remaining tissue, once.
            const double BodyKg=64.-H.LostKg();
            Kick+=(Kick-FragmentVelocity)*(Kg/BodyKg);
            if(H.HasPose) for(int i=0;i<10;++i)
                FragmentVelocity+=H.JointSpeed[i]*(H.BoneMass(i)/BodyKg);
        }
    }
    if(!H.Down) {
        CrowdVoice(H,ECrowdVoice::Pain,1.2f);
        Ragdoll(H,Kick);
        Incident(Hit,false);
    } else {
        SplitFabric(H,Scan);
        for(int i=0;i<H.Bones.Num();i++) H.Bones[i]->SetMassOverrideInKg(NAME_None,H.BoneMass(i),true);
    }
    if(!Tear) return;
    Splatter(Hit,Force); Sound(TEXT("cut1"),Hit);
    FPart Food; Food.Kind=FPart::Meat; Food.Finish=TEXT("cut");Food.Food=Kg;
    Food.Size=V(52,42,38)*FMath::Pow(Kg/18.,1./3.);
    Food.Center=Hit+Force.GetSafeNormal()*(24.+Food.Size.X*.5)+Up*15;
    if(auto* Lump=Add(Food,FragmentVelocity,Random.VRand()*7)) H.Scraps.Add(Lump);
    UE_LOG(LogTemp,Display,TEXT("Impact %.1f cm/s released %.2f kg. Remaining body %.2f kg"),Speed,Kg,64.-H.LostKg());
}

// A collision resolved against a fixed pane can arrest a ragdoll before
// the game receives the contact. Sweep the fast body first. The loose
// fragments carry the remaining impact through Chaos on the same step.
void FStreet::BreakThrough(FPedestrian& H,float Dt)
{
    auto* Chest=H.Bones[0];
    const V Speed=Chest->GetPhysicsLinearVelocity();
    if(Speed.SizeSquared()<280.*280.) return;
    const V Start=Chest->GetComponentLocation();
    const V End=Start+Speed*Dt;
    FCollisionQueryParams Query;
    for(auto* Limb:H.Bones) Query.AddIgnoredComponent(Limb);
    FHitResult Hit;
    if(!World->SweepSingleByChannel(Hit,Start,End,Chest->GetComponentQuat(),ECC_Visibility,
        Chest->GetCollisionShape(2.f),Query)) return;
    auto* Part=Parts.Find(Hit.GetComponent());
    if(!Part||Part->Kind!=FPart::Wall||Part->Size.X>=7||!Part->Finish.EndsWith(TEXT("_pane"))) return;
    const V Normal=Part->Angle.Vector();
    const double Energy=.5*Chest->GetMass()*FMath::Square((Speed|Normal)*.01);
    if(Energy<135.) return;
    constexpr double Debit=115.;
    const double Retained=FMath::Sqrt(1.-Debit/Energy);
    const V Loss=Normal*(Speed|Normal)*(1.-Retained);
    const FPanePulse Pulse{Loss*Chest->GetMass(),Debit,Chest->GetCollisionShape().GetExtent().GetAbsMin()};
    Impact(Hit,Speed*.52,FMath::Clamp(Energy/1300.,.22,1.3),Chest->GetMass(),Chest,&Pulse);
    Chest->AddImpulse(-Loss,NAME_None,true);
    UE_LOG(LogTemp,Display,TEXT("Body struck glass at %.1f J"),Energy);
}

static double PassingFocus(double Range,double Until)
{
    return (1.-FMath::SmoothStep(113.,226.,Range))*(1.-FMath::SmoothStep(.31,.57,Until));
}

// A sudden footfall can draw the eye even from behind. Remember the
// direction of this sound, without tracking a runner through the crowd.
void FStreet::HearStep(const FPedestrian& Runner,V Heel,V Motion)
{
    for(auto& Listener:Crowd) {
        if(&Listener==&Runner||!Listener.Body||Listener.Escaped||Listener.Down||
           Listener.Hiding||Listener.Stumble>0.||Time-Listener.HeardAt<.57f) continue;
        if(Listener.Alarm&&(Listener.PassingPeer!=INDEX_NONE||Listener.Speed<=126.f)) continue;
        const V Ear=Listener.Body->GetComponentLocation()+Up*FPedestrian::SightHeight;
        const V To=Heel-Ear;
        if(To.SizeSquared2D()>=330.*330.||FMath::Abs(To.Z+FPedestrian::SightHeight+Listener.Body->GetScaledCapsuleHalfHeight())>=105.) continue;
        const V Direction=Dir(To);
        const V Relative=Flat(Listener.Heading*Listener.Speed-Motion);
        const double Closing=Relative|Direction;
        if(Closing<=0.) continue;
        // A fast approach can reach the shoulder before the next
        // audible step. Use only the course at this heel strike.
        // A distant sound has little weight even on a collision course.
        const double Until=FMath::Min(.57,(To|Relative)/Relative.SizeSquared());
        // A heel can land on a new crossing between route decisions.
        // Let the runner check it only within the current passing span.
        if(Listener.Alarm&&PassingFocus(To.Size2D(),Until)<=0.) continue;
        const double Heard=1.-FMath::SmoothStep(158.,330.,To.Size2D());
        const double Near=1.-FMath::SmoothStep(158.,330.,(To-Relative*Until).Size2D());
        const double Level=FMath::SmoothStep(0.,245.,Closing)*FMath::Lerp(Heard,Near,Heard);
        if(Trace(Ear,Heel+Up*4.,0,Listener.Body,Runner.Body).bBlockingHit) continue;
        if(Listener.Alarm) {
            // Nominate a peer only. The eyes still need a clear view of
            // the closing person. No route weight or change of stride.
            Listener.PassingLook=V::ZeroVector;
            Listener.PassingPeer=int(&Runner-Crowd.GetData());
            continue;
        }
        Listener.HeardStep=Direction*Level;
        Listener.HeardAt=Time;
    }
}

static FVector2D PassingTurn(double Bearing,double RibYaw,double Focus)
{
    // The advancing shoulder can already supply part or all of the
    // requested glance. Leave the opposite half of the stride intact.
    const double Request=FMath::Clamp(Bearing*.17,-.135,.135)*Focus;
    const double Supplied=FMath::Clamp(RibYaw,FMath::Min(0.,Request),FMath::Max(0.,Request));
    return FVector2D(FMath::Clamp(Bearing,-.46,.46)*Focus,Request-Supplied);
}

// Once a runner has seen a crossing, use the actual walker until
// closest approach. A successful turn often clears the route score
// before the two shoulders have passed. Keep the existing turn limits.
FVector2D FStreet::PassingGlance(FPedestrian& Runner,V At,Rot Facing,double RibYaw) const
{
    const int Id=Runner.PassingPeer;
    Runner.PassingPeer=INDEX_NONE;
    if(!Crowd.IsValidIndex(Id)) return FVector2D::ZeroVector;
    const auto& Other=Crowd[Id];
    if(!Other.Body||Other.Down||Other.Escaped) return FVector2D::ZeroVector;
    const V To=Other.Body->GetComponentLocation();
    const V Delta=To-At;
    const V Closing=Runner.Heading*Runner.Speed-Other.Heading*Other.Speed;
    const double Until=(Delta|Closing)/FMath::Max(1.,Closing.SizeSquared());
    if(Until<=0.||FMath::Abs(Delta.Z)>=105.) return FVector2D::ZeroVector;
    const V Local=Facing.UnrotateVector(Delta);
    const double Bearing=FMath::Atan2(Local.Y,Local.X);
    const double Peripheral=1.-FMath::SmoothStep(99.,143.,FMath::Abs(FMath::RadiansToDegrees(Bearing)));
    const double Passing=PassingFocus(Delta.Size2D(),Until);
    const double Focus=Peripheral*FMath::Max(Runner.PassingLook.Size(),Passing);
    if(Focus<=0.) return FVector2D::ZeroVector;
    const V Eye=Up*FPedestrian::SightHeight;
    if(Trace(At+Eye,To+Eye,0,Runner.Body,Other.Body).bBlockingHit) return FVector2D::ZeroVector;
    Runner.PassingPeer=Id;
    return PassingTurn(Bearing,RibYaw,Focus);
}

// The impact draws attention at different times along the block.
// Seeing the animal during that pause takes the same clear sightline
// as spotting it later. Incident and collapse alarms travel separately.
FStreet::ESighting FStreet::WitnessSight(int WalkerId,V At,V Seen,float Dt) const
{
    const auto& Walker=Crowd[WalkerId];
    const double Range=V::Distance(Seen,At);
    bool Watching=false;
    if(Stage==Landing&&!Walker.Alarm) {
        const double Delay=.24+.142*((WalkerId*7+1)%9);
        const double NoticeAt=.84+Delay*.36+Range*.00019;
        if(StageTime<NoticeAt) return ESighting::None;
        const double AlarmAt=NoticeAt+Delay*(.42+.00055*Range);
        Watching=StageTime<AlarmAt&&Player.Charge<.36&&Range<1370;
    }
    double Reach=1320.;
    for(const auto* Hunter:{&Player,&Rival})
        if(Hunter->Body&&Hunter->Mass>=Tune.PanelMass&&Seen.Equals(Hunter->Pos()))
            Reach=FMath::Max(Reach,double(Hunter->Radius()*Tune.GiantNotice));
    if(!Watching&&(Dt<=0.||Range>=Reach)) return ESighting::None;
    const auto Sight=WitnessBarrier(At+Up*FPedestrian::SightHeight,Seen,0,Walker.Body);
    if(Sight.bBlockingHit&&Sight.GetComponent()!=Player.Body&&Sight.GetComponent()!=Rival.Body)
        return ESighting::None;
    return Watching?ESighting::Watch:ESighting::Alarm;
}

FHitResult FStreet::WalkClearance(const FPedestrian& H,V P,V Goal,float& LaneWidth) const
{
    // Match the top and side clearance of the waist sweep, including
    // the shin down to the highest tread the feet can mount.
    FCollisionQueryParams LaneQuery;
    LaneQuery.AddIgnoredComponent(H.Body);
    auto SweepLane=[&]() {
        const float Drop=.5f*(float(FPedestrian::MinTreadDepth)-LaneWidth);
        FHitResult LaneHit;
        World->SweepSingleByChannel(LaneHit,P-Up*Drop,Goal-Up*Drop,FQuat::Identity,
            ECC_Visibility,FCollisionShape::MakeCapsule(LaneWidth,LaneWidth+Drop),LaneQuery);
        return LaneHit;
    };
    const auto Test=SweepLane();
    // Only the safety margin may overlap at the start. All bearings
    // in the same route search share this reduced clearance.
    if(!Test.bStartPenetrating||LaneWidth<=H.Body->GetScaledCapsuleRadius()) return Test;
    LaneWidth=H.Body->GetScaledCapsuleRadius();
    return SweepLane();
}

// Both the route forecast and the loaded step use the current support.
// A boot standing in water has the same grip as one on a soaked road.
float FStreet::PedestrianGrip(const FPedestrian& H) const
{
    float Film=Wet;
    if(H.HasPose&&Film<1.f&&Tune.WetSlip>0.f&&!Bursts.IsEmpty()) {
        int LoadedShoes=0,WetShoes=0;
        const auto* Outfit=Scans.Find(H.Id);
        for(int b=0;b<2;++b) if(const auto* Deck=H.Soles[b].Support.Get()) {
            ++LoadedShoes;
            V Tread=Deck->GetComponentTransform().TransformPosition(H.Soles[b].Local)-Up*(BootPivot*PedestrianHeight);
            if(Outfit&&!Outfit->IsEmpty()&&(*Outfit)[0].Outsole[b].IsValid) {
                const FScan& Scan=(*Outfit)[0];
                const double Roll=H.FootPitch[b];
                const double Station=Scan.AnkleLift(b,Roll).X+SoleStation(Scan,b,Roll);
                Tread+=Rot(0.,H.FootYaw[b],0.).Vector()*(Station*PedestrianHeight);
            }
            for(const auto& Pool:Bursts) if(Pool.ContactCell(Tread)!=INDEX_NONE) {++WetShoes;break;}
        }
        if(WetShoes) Film=FMath::Lerp(Film,1.f,float(WetShoes)/float(LoadedShoes));
    }
    return 1.f-Film*.36f*Tune.WetSlip;
}

void FStreet::People(float Dt)
{
    TRACE_CPUPROFILER_EVENT_SCOPE(Meatbash_Street_People);
    if(Crowd.IsEmpty()) {
        for(int i=0;i<54;i++) {
            auto& H=Crowd.AddDefaulted_GetRef();
            // Stagger opposite pavements by one scan. This assignment
            // depends only on the persistent crowd index, never on a
            // change in visibility, simulation order or alarm state.
            const int Look=i<2?i:(i/2+i%2)%3;
            // Alternate the two jacket silhouettes on opposite walks.
            const bool FieldCoat=Look==0&&(i<2||i%6==5);
            const bool Commuter=Look==0&&!FieldCoat&&(i/6)%3!=1;
            H.Id=FieldCoat?TEXT("fieldjacket"):Commuter?TEXT("commuter"):StreetOutfits[Look].Name;
            H.Body=Component<UCapsuleComponent>();H.Body->SetCapsuleSize(28,88);
            H.Last=i<2?V(333+i*281,-305+i*610,92):V((i-8)*464,(i%2?1:-1)*683,102);
            H.Cycle=FMath::Fmod(i*2.399963,2*PI);
            // The first two walk along the street. The others head
            // across it from opposite sides, even before Chaos is ready.
            H.Heading=i<2?V(i?-1:1,0,0):V(0,i%2?-1:1,0);
            if(i>=14) {
                int k=(i-14)%20;
                V Mid((i>=34?1:-1)*FInvasion::Spacing*CityBlockCm,0,0);
                Rot Turn(0,(k/5)*90,0);
                H.Last=Mid+Turn.RotateVector(V(911+(k%5)*562,692,102));
                H.Heading=Turn.Vector();
                // The two groups bound for the crossing use opposite
                // walks. Keep the same crowd indices and saved outfits.
                if(k%5==2) {
                    const int Pair=k/5;
                    const double Side=i>=34?1.:-1.;
                    const double Stop=Pair<2?-911.:911.;
                    const double Gap=(Pair%2)*203.;
                    H.Last=V(CityBlockCm+FMath::Sign(Stop)*(FMath::Abs(Stop)+Gap),
                        Side*(Pair%2?642.:692.),102.);
                    H.Heading=V(-FMath::Sign(Stop),0.,0.);
                }
            }
            if(Breach&&i==0) {H.Last=V(1740,595,102);H.Heading=-V::ForwardVector;}
            H.Body->SetWorldLocation(H.Last); Solid(H.Body,false);
            H.Body->SetCollisionResponseToChannel(ECC_Camera,ECR_Ignore);
            H.Model=Model(H.Id,H.Last-Up*88,PedestrianHeight);
            // Blood on clothing is soaked in through vertex colour; a
            // projected street pool would only streak across the folds.
            if(H.Model) H.Model->SetReceivesDecals(false);
            // Linear reflectance relative to the scanned fabric. Keep the
            // original garment in each rotation, and its wear on every dye.
            static const V Dye[]={{2.39,1.58,.85},{1.55,.47,.29},{.39,.71,.66},{.28,.29,.36},
                {1.95,.79,.37},{.75,.31,.38},{.49,.72,1.14},{.71,.86,.46},{1.17,.81,.39}};
            const int Coat=(1+i/3+3*(i%3))%(UE_ARRAY_COUNT(Dye)+1);
            if(Coat&&!Commuter&&(!FieldCoat||Coat!=1)) {
                const V Cloth=Dye[Coat-1]*(Look==2?.61:Look==1?1.68:1.51);
                H.Model->SetCustomPrimitiveDataVector4(0,FVector4(Cloth,1+Look));
            }
            H.Bind.Init(FTransform::Identity,10);
            H.Plants[0]=H.Plants[1]=H.Last-Up*88;
        }
        SeedCrowd();
    }
    CrowdStep(Dt);
    FShoulderReplies Replies;
    TArray<TUniqueFunction<void()>,TInlineAllocator<2>> Reaching;
    for(auto& H:Crowd) {
        if(H.Escaped) continue;
        H.WalkStep=V::ZeroVector;
        V Where=H.Bones.IsEmpty()?H.Body->GetComponentLocation():H.Bones[0]->GetComponentLocation();
        if(V::DistSquared2D(Where,Player.Pos())>6300.*6300.) {
            const auto& District=Districts[1+FInvasion::City(FMath::RoundToInt(Where.X/CityBlockCm))];
            if(!H.Down&&District.Evacuate()&&H.Alarm>=1&&V::DistSquared2D(H.Last,District.Last)>4200.*4200.) Evacuate(H);
            if(H.Model->IsVisible()) H.Model->SetVisibility(false);
            continue;
        }
        auto QueueSkin=[&]() {
            auto& Target=CrowdPoses.AddDefaulted_GetRef();
            Target.Index=&H-Crowd.GetData();
            return Target.Bones;
        };
        if(H.Down) {
            if(H.Bones.IsEmpty()) continue;
            BreakThrough(H,Dt);
            if(!H.Model->IsVisible()) H.Model->SetVisibility(true);
            const float Before=H.BloodAge;
            H.BloodAge+=Dt;
            // Blood in the clothes dries with the blood on the street.
            if(Before<Tune.BloodDry+1.f&&FMath::FloorToInt(Before*4.f)!=FMath::FloorToInt(H.BloodAge*4.f))
                H.Model->SetCustomPrimitiveDataFloat(4,1.f-FMath::Clamp(H.BloodAge/Tune.BloodDry,0.f,1.f));
            if(H.Eaten>0.f) {
                // The emptied clothes lie on the street under each bone.
                if((H.GroundAge+=Dt)>.4f) {
                    H.GroundAge=0.f;
                    const FTransform& Laid=H.Model->GetComponentTransform();
                    for(int b=0;b<10&&b<H.Bones.Num();++b) {
                        const V At=H.Bones[b]->GetComponentLocation();
                        FHitResult Floor;
                        if(World->LineTraceSingleByChannel(Floor,At+Up*4.,At-Up*160.,ECC_Camera,
                            FCollisionQueryParams(SCENE_QUERY_STAT(RemainsFloor),false)))
                            H.Ground[b]=Laid.InverseTransformPosition(Floor.ImpactPoint).Z;
                        else H.Ground[b]=Laid.InverseTransformPosition(At-Up*12.).Z;
                    }
                }
                // Empty clothes weigh a kilogram or two. Let them fall, then
                // pin them so passing feet do not drag them across the road.
                bool Asleep=H.BloodAge>.5f;
                for(auto* Bone:H.Bones) Asleep&=!Bone->IsAnyRigidBodyAwake();
                const bool Lain=Asleep||H.BloodAge>4.f;
                if(H.FleshLeft()<=.01f&&Lain&&H.Bones[0]->IsSimulatingPhysics())
                    for(auto* Bone:H.Bones) {
                        Bone->SetSimulatePhysics(false);
                        Bone->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
                    }
                // A still, emptied body needs no skinning until it moves
                // or is bitten again. Skin it once more after it settles.
                bool Still=H.BloodAge>.7f&&H.EmptiedFor==H.Eaten&&H.GroundAge>0.f;
                for(auto* Bone:H.Bones) Still&=!Bone->IsAnyRigidBodyAwake();
                if(Still&&H.Settled) continue;
                H.Settled=Still;
            }
            FTransform* Pose=QueueSkin();
            for(int i=0;i<10;i++)
                Pose[i]=(H.Bind[i]*H.Bones[i]->GetComponentTransform()).GetRelativeTransform(H.Model->GetComponentTransform());
            continue;
        }
        V P=H.Body->GetComponentLocation();
        V Away=P-Player.Pos();
        // A visible animal beside the road is a threat to a witness
        // even while its attention is elsewhere.
        const bool RivalPresent=!Won&&Rival.Mass>0&&Rival.Hide->IsVisible();
        const bool CloserRival=RivalPresent&&V::DistSquared(P,Rival.Pos())<Away.SizeSquared();
        if(CloserRival) Away=P-Rival.Pos();
        const bool AtCollapse=Time-FallStart<5&&V::Dist2D(P,FallCenter)<3150;
        if(AtCollapse) {Away=P-FallCenter; H.Danger=FallCenter; H.Alarm=1;}
        bool Flooded=false;
        for(const auto& Wave:Bursts) {
            const double WetHeight=Wave.ImmersionDepth(P,H.Body->GetScaledCapsuleHalfHeight());
            if(WetHeight<=6.) continue;
            Flooded=true;
            Away=P-Wave.Origin; H.Danger=Wave.Origin; H.Alarm=1;
            if(WetHeight<=63.) continue;
            // Keep the walker's measured momentum. This frame's water
            // pass ran before these bones existed. Give each immersed
            // limb its first local drag and buoyancy, including recoil
            // on the water columns, once here on the handoff.
            Injure(H,V::ZeroVector);
            for(auto& Stream:Bursts) Stream.PushBones(H.Bones,Dt);
            break;
        }
        if(H.Down) continue;
        const int PedestrianId=int(&H-Crowd.GetData());
        V Seen=P-Away;
        auto Sighting=WitnessSight(PedestrianId,P,Seen,Dt);
        // A wall masking the nearer animal need not hide the other one.
        // Water and falling masonry retain their own alarm priority.
        if(Sighting==ESighting::None&&RivalPresent&&!AtCollapse&&!Flooded) {
            const V FarHunter=CloserRival?Player.Pos():Rival.Pos();
            Sighting=WitnessSight(PedestrianId,P,FarHunter,Dt);
            if(Sighting!=ESighting::None) { Seen=FarHunter; Away=P-Seen; }
        }
        const bool Watching=Sighting==ESighting::Watch;
        if(Watching) H.Danger=Seen;
        bool SeesHunter=false;
        if(Sighting==ESighting::Alarm) {
            // A new threat can cut directly across the current
            // route before the next staggered planning update.
            SeesHunter=Seen.Equals(Player.Pos(),1.)||(RivalPresent&&Seen.Equals(Rival.Pos(),1.));
            if(H.Alarm==0||H.Hiding||V::DistSquared2D(H.Danger,Seen)>340.*340.) H.Decision=0;
            H.Danger=Seen;
            H.Hiding=false;
            H.Alarm=FMath::Max(H.Alarm,.01f);
        }
        Evade(H,P,Watching,Dt,Flooded);
        // The temperament can hold a person in place, turn them toward
        // the animal or send them at it. Water and collapse still win.
        const FCrowdOrders Orders=Think(H,PedestrianId,P,SeesHunter,AtCollapse||Flooded,Dt);
        V Wish=Orders.Steer?Orders.Wish:H.Alarm&&!H.Route.IsNearlyZero()?H.Route:H.Heading;
        float WishWidth=29.f;
        const auto Wall=WalkClearance(H,P,P+Wish*106.,WishWidth);
        if(Wall.bBlockingHit) {
            // On a glancing approach, peel along the open side. Adding
            // the same left turn on both approaches can steer the runner
            // straight back across the obstacle the route just avoided.
            const V Side=Up^Wish;
            Wish=Dir(Wall.ImpactNormal+((Side|Wall.ImpactNormal)<0.?-Side:Side));
            H.Decision=0;
        }
        // Accelerate out of the startle. Rain reduces braking and limits
        // change of direction, so the planted foot can slide on a sharp turn.
        // Traction comes from the previous support. A free leg can
        // change its landing point in flight, not the runner's velocity.
        // Integrate the available grip over the shorter contact time.
        static const FGait Gait;
        // A remote cut can replace a whole road panel halfway through
        // stance. Keep the same world anchor only on a matching tread.
        if(H.HasPose) for(int b=0;b<2;b++) {
            auto& Lock=H.Soles[b];
            if(!Lock.Support.IsStale()) continue;
            Lock.Support.Reset();
            const V Sole=H.Plants[b]-Up*(BootPivot*PedestrianHeight);
            const auto Ground=Trace(Sole+Up*2.,Sole-Up*2.,0,H.Body);
            if(Ground.bBlockingHit&&!Ground.bStartPenetrating&&Ground.ImpactNormal.Z>.51) {
                H.Plants[b].Z=Ground.ImpactPoint.Z+BootPivot*PedestrianHeight;
                Lock.Support=Ground.GetComponent();
                Lock.Local=Lock.Support->GetComponentTransform().InverseTransformPosition(H.Plants[b]);
            }
            if(Review) UE_LOG(LogTemp,Display,TEXT("Tread change %.3f id %d foot %d %s"),
                Time,PedestrianId,b,*GetNameSafe(Lock.Support.Get()));
        }
        const float Grip=PedestrianGrip(H);
        const bool Supported=H.Soles[0].Support.IsValid()||H.Soles[1].Support.IsValid();
        const double Duty=FMath::Min(1.,2.*Gait.Stance(H.Speed));
        const double LoadTime=!H.HasPose||H.Speed==0.?Dt:Supported?Dt/Duty:0.;
        // At walking speed the pelvis and a planted shoe can only
        // follow a short pivot. Let the next heel take the rest of the
        // turn before the capsule can cut across the support leg.
        V Old=H.Heading;
        if(LoadTime>0.) H.Heading=FMath::RInterpConstantTo(Old.Rotation(),Wish.Rotation(),Dt,H.LoadedTurnRate(Grip)).Vector();
        const double PreviousSpeed=H.Speed;
        float TargetSpeed=Watching||H.Hiding?0:H.Alarm?FMath::SmoothStep(.41f,1.f,H.Alarm)*(421+(&H-Crowd.GetData())%5*21):103;
        if(H.Alarm) TargetSpeed*=Tune.FleeSpeed;
        if(Orders.Steer) TargetSpeed=Orders.Speed;
        TargetSpeed*=FMath::Clamp(.58+.42*(Wish|H.Heading),.11,1.);
        // Rebound supplies the impact, even in flight. Braking is a
        // separate action by the loaded leg on the recovery step.
        const double Kick=FMath::Square(FMath::SmoothStep(.25,.491,H.Stumble))*H.OffBalance;
        if(Kick>0.) TargetSpeed=FMath::Min(TargetSpeed,float(H.Speed*(1.-.49*Kick)));
        // Give a walker time to place a braking heel. At a full
        // sprint the available stopping distance demands faster steps.
        const float BrakeRate=FMath::Lerp(341.f,732.f,FMath::SmoothStep(96.f,331.f,H.Speed));
        // The chosen escape route may already be clear while the
        // actual feet are still turning toward it. Brake on the
        // current bearing with room for a final loaded stride.
        if(H.Speed>160.f&&H.Alarm>0.f&&H.Stumble<=0.) {
            const double Decel=BrakeRate*Grip;
            const double Stop=H.Speed*H.Speed/(2.*Decel)+H.Speed*.18+29.;
            float BrakeWidth=32.f;
            const auto Barrier=WalkClearance(H,P,P+H.Heading*Stop,BrakeWidth);
            if(Barrier.bBlockingHit&&!Barrier.bStartPenetrating&&
                !Cast<UCapsuleComponent>(Barrier.GetComponent())&&(Barrier.ImpactNormal|H.Heading)<-.43) {
                const double Available=FMath::Max(.0,Barrier.Distance-33.-H.Speed*.12);
                TargetSpeed=FMath::Min(TargetSpeed,float(FMath::Sqrt(2.*Decel*Available)));
                H.Decision=0.f;
            }
        }
        const float NextSpeed=FMath::FInterpConstantTo(H.Speed,TargetSpeed,LoadTime,Grip*(TargetSpeed>H.Speed?438.f:BrakeRate));
        if(LoadTime>0.) {
            // Turning and braking share the same horizontal impulse.
            // At walking speed the trunk can pivot above both shoes.
            const V Initial=Old*H.Speed;
            const V Demand=H.Heading*NextSpeed-Initial;
            const V Velocity=Initial+Demand.GetClampedToMaxSize(Tune.Gravity*Grip*LoadTime);
            H.Speed=Velocity.Size2D();
            if(H.Speed>1.) H.Heading=Dir(Velocity);
        }
        float Speed=H.Speed;
        // A graze can push a bystander sideways or forward. Carry
        // the kick into the same sweep that blocks the next stride.
        const V StrideVelocity=H.Heading*Speed+H.Rebound*(232.*Kick);
        const V OffsetStep=StrideVelocity*Dt;
        V ArmStep=OffsetStep;
        V Next=P+OffsetStep;
        // MoveComponent ignores sibling components of the street actor.
        // Sweep at chest height, including the lean ahead of the hips.
        // Keep tangential travel so a shoulder can slide around a corner.
        FHitResult Chest;
        bool ChestArrest=false;
        const double ChestLead=FMath::SmoothStep(76.,361.,double(Speed))*16.;
        // A stationary bystander can still be pushed by another walker.
        if(Dt>0&&(Speed>0||!OffsetStep.IsNearlyZero())) {
            const V Center=P+Up*29.;
            const V Ahead=Center+H.Heading*ChestLead+OffsetStep;
            Chest=Trace(Center,Ahead,29.,H.Body);
            if(Chest.bBlockingHit&&FMath::Abs(Chest.ImpactNormal.Z)<.72) {
                const V N=Dir(Chest.ImpactNormal);
                const V Step=Next-P;
                const double Inward=FMath::Max(.0,-(Step|N));
                const double Shortfall=FMath::Max(.0,V::Dist(Center,Ahead)-Chest.Distance);
                const double Arrest=FMath::Min(Inward,Shortfall*FMath::Max(.0,-(Dir(Ahead-Center)|N)));
                Next+=N*Arrest;
                // Keep the airborne cadence until a shoe lands. A rebound
                // can move the chest independently of the walking speed.
                if(Kick==0.&&Arrest>0.) {
                    auto* Stop=Chest.GetComponent();
                    if(Stop&&!Cast<UCapsuleComponent>(Stop)&&!Stop->IsSimulatingPhysics()&&
                        Stop->GetComponentVelocity().IsNearlyZero()) {
                        // The wrist cannot spend travel the chest lost to
                        // a fixed face. Keep the slide along it and the
                        // incoming velocity for the impact itself.
                        ArmStep=Next-P;
                        ChestArrest=Supported;
                    }
                }
                H.Decision=0.f;
            }
            // The kick ends before normal braking resumes. Keep the
            // low lane sweep through the moving recovery steps too.
            if(H.Stumble>0.&&!Next.Equals(P)) {
                float HipWidth=H.Body->GetScaledCapsuleRadius();
                const auto ShinStop=WalkClearance(H,P,Next,HipWidth);
                if(ShinStop.bBlockingHit) {
                    const V N=Dir(ShinStop.ImpactNormal);
                    const double Inward=FMath::Max(0.,-((Next-P)|N));
                    Next+=N*(Inward*(1.-ShinStop.Time));
                    if(Inward>0.) H.Decision=0.f;
                }
            }
        }
        auto Floor=Trace(Next,Next-Up*200,0,H.Body);
        // A ray can meet the sloped lip instead of the tread. Probe
        // inside that edge and only accept a walkable step up or down.
        if(Floor.bBlockingHit&&!Floor.bStartPenetrating&&Floor.ImpactNormal.Z<.55&&
            FMath::Abs(Floor.Distance-88.)<23.) {
            const V Inner=Next-Dir(Floor.ImpactNormal)*3.;
            const auto Upper=Trace(Inner,Inner-Up*120.,0,H.Body);
            if(Upper.bBlockingHit&&!Upper.bStartPenetrating&&Upper.ImpactNormal.Z>.78&&
                FMath::Abs(Upper.Distance-88.)<23.) Floor=Upper;
        }
        if(Dt>0&&(!Floor.bBlockingHit||Floor.Distance>143)) {
            // The skeleton already carries the velocity of the last
            // supported stride. Gravity takes over at the missing floor.
            Injure(H,H.HasPose?V::ZeroVector:H.Heading*Speed);
            continue;
        }
        // A probe that begins inside a wall reports its origin as the
        // contact. Treat that as a blocked stride, never as a new floor.
        if(Floor.bBlockingHit&&(Floor.bStartPenetrating||Floor.Distance<FPedestrian::MinTreadDepth||Floor.ImpactNormal.Z<.55)) {
            if(Review) UE_LOG(LogTemp,Display,TEXT("Blocked foot %.3f id %d at %s toward %s hit %s depth %.3f normal %s start %d object %s"),
                Time,PedestrianId,*P.ToCompactString(),*Next.ToCompactString(),*Floor.ImpactPoint.ToCompactString(),Floor.Distance,
                *Floor.ImpactNormal.ToCompactString(),int(Floor.bStartPenetrating),*GetNameSafe(Floor.GetComponent()));
            Next=P;
            H.Decision=0;
            H.Heading=Dir((Up^H.Heading)+Floor.ImpactNormal);
        } else if(Floor.bBlockingHit) Next.Z=Floor.ImpactPoint.Z+88;
        FHitResult Block;
        H.Body->SetWorldLocation(Next,true,&Block);
        P=H.Body->GetComponentLocation();
        const double LastTrip=H.Stumble;
        H.Stumble=FMath::Max(.0,H.Stumble-Dt);
        if(LastTrip>.27&&H.Stumble<=.27&&H.Falling) {
            H.Falling=false;
            // Preserve the last brace and the measured limb velocities.
            // Adding the runner's speed again would launch the body.
            Injure(H,H.HasPose?V::ZeroVector:Old*PreviousSpeed);
            continue;
        }
        // Both walkers start recovery at the end of the contact step.
        // Never spend a fresh rebound on the step that led into it.
        const int ReplyIndex=Replies.IndexOfByPredicate([&](const FShoulderReply& R){return R.To==&H;});
        if(ReplyIndex!=INDEX_NONE) {
            Replies[ReplyIndex].Apply();
            Replies.RemoveAtSwap(ReplyIndex);
        }
        // The torso capsule can clear a corner the outboard shoulder
        // catches. Probe at the actual height of the leading deltoid.
        if(Dt>0&&Speed>91&&H.HasPose&&H.Stumble==0.) {
            const V Right=Up^Old;
            FHitResult Arms[2];
            bool Hands[2];
            for(int b=0;b<2;b++) {
                const double Sign=b?1.:-1.;
                const int Id=3+4*b;
                const FTransform& Prior=H.Model->GetComponentTransform();
                const V Start=Prior.TransformPosition(H.Bind[Id].TransformPosition(Joints[Id]))+Right*Sign*3.;
                const V Palm=Prior.TransformPosition(H.Bind[Id+1].TransformPosition(TipOf(Id+1)));
                auto& Graze=Arms[b];
                Graze=Trace(Start,Start+ArmStep,10.,H.Body);
                const auto Hand=Trace(Palm,Palm+ArmStep,7.,H.Body);
                // The wrist can reach a back before either shoulder
                // touches. The chest sweep only predicts clearance.
                Hands[b]=Hand.bBlockingHit&&FMath::Abs(Hand.ImpactNormal.Z)<.72&&
                    (!Graze.bBlockingHit||Hand.Time<Graze.Time);
                if(Hands[b]) Graze=Hand;
            }
            // Both limbs sweep the same stride. Test the first contact
            // before a chest fallback can pre-empt the opposite wrist.
            const int FirstArm=Arms[1].bBlockingHit&&(!Arms[0].bBlockingHit||Arms[1].Time<Arms[0].Time)?1:0;
            for(int Pass=0;Pass<2;++Pass) {
                const int b=FirstArm^Pass;
                const double Sign=b?1.:-1.;
                auto& Graze=Arms[b];
                const bool HandFirst=Hands[b];
                const bool AtShoulder=!HandFirst&&Graze.bBlockingHit;
                if(!Graze.bBlockingHit&&Chest.bBlockingHit) Graze=Chest;
                if(!Graze.bBlockingHit&&Block.bBlockingHit) Graze=Block;
                if(!Graze.bBlockingHit||FMath::Abs(Graze.ImpactNormal.Z)>.72) continue;
                V Normal=Dir(Graze.ImpactNormal);
                if(!HandFirst&&(Normal|Right)*Sign>.17) continue;
                auto* GrazeBody=Graze.GetComponent();
                auto* Other=Crowd.FindByPredicate([&](const FPedestrian& A){return A.Body==GrazeBody;});
                if(Other&&!HandFirst&&!AtShoulder) continue;
                // The planted foot has already steered this sweep. Use
                // its incoming velocity, before the wall arrests travel.
                V Relative=StrideVelocity;
                double FlankShare=Other?.54:1.;
                if(Other) Relative-=Other->Heading*Other->Speed;
                else if(GrazeBody&&GrazeBody->IsRegistered()&&GrazeBody->IsSimulatingPhysics()) {
                    Relative-=GrazeBody->GetPhysicsLinearVelocityAtPoint(Graze.ImpactPoint);
                    // A loose piece can recoil and turn. Use the runner's
                    // share of the stop for balance only. The physical
                    // collision still owns the impulse on the piece.
                    const auto* LoosePart=Parts.Find(GrazeBody);
                    if(LoosePart&&LoosePart->Kind==FPart::Loose) {
                        if(const auto* Rigid=GrazeBody->GetBodyInstance()) {
                            const double FlankKg=PointMass(*Rigid,Graze.ImpactPoint,Normal);
                            FlankShare=FlankKg/(FlankKg+64.-H.LostKg());
                        }
                    }
                }
                const double Closing=FMath::Max(.0,-(Relative|Normal))*FlankShare;
                if(Other&&Closing>0.) {
                    // A radial capsule normal goes straight through the
                    // recipient’s centre and produces zero turning moment.
                    // Cloth dragging across the back also transfers a
                    // tangential impulse, bounded by the contact friction.
                    const V Tangent=V::VectorPlaneProject(Relative,Normal);
                    const V Drag=(Tangent*.32).GetClampedToMaxSize(Closing*(.63-.23*Wet));
                    Normal=Dir(Normal*Closing-Drag);
                }
                CheckShoulder(H,Normal,Closing,Sign,Wet,Graze.ImpactPoint,HandFirst);
                if(Other) {
                    if(HandFirst&&H.Stumble>0.) {
                        // The movement capsule reports initial contact.
                        // Follow the nearest point of the actual garment
                        // for the fraction of a stride that loads the arm.
                        H.HandContact={int(Other-Crowd.GetData()),INDEX_NONE};
                    }
                    const V Offset=Graze.ImpactPoint-Other->Body->GetComponentLocation();
                    const double Side=(Offset|(Up^Other->Heading))>=0?1.:-1.;
                    CheckShoulder(*Other,-Normal,Closing,Side,Wet,Graze.ImpactPoint,false,Other>&H?&Replies:nullptr);
                }
                if(H.Stumble>0.) {
                    if(Review) UE_LOG(LogTemp,Display,TEXT("%s catch %.3f pedestrian %d other %d speed %.1f falling %d peer %d object %s"),
                        HandFirst?TEXT("Hand"):AtShoulder?TEXT("Shoulder"):TEXT("Chest"),
                        Time,PedestrianId,int(Other!=nullptr),Closing,int(H.Falling),Other?int(Other-Crowd.GetData()):INDEX_NONE,
                        *GetNameSafe(Graze.GetComponent()));
                    break;
                }
            }
        }
        H.WalkStep=P-H.Last;
        double Travel=Flat(H.WalkStep).Size();
        // A wall or another pedestrian can arrest root travel in a
        // single sweep. Keep the approaching gait until the upper body
        // has taken the load. A switch to a walk on the hit frame drew
        // the hips and the reaching shoulder back before contact.
        const double Pace=Dt>0.?Travel/Dt:0.;
        // The current catch uses the incoming stride. The next one
        // starts with only the speed left after the fixed obstruction.
        if(ChestArrest) H.Speed=FMath::Min(double(Speed),Pace);
        const double ApproachSpeed=FMath::Max(Pace,Speed*FMath::SmoothStep(.31,.491,H.Stumble));
        double Run=FMath::SmoothStep(126.,365.,ApproachSpeed);
        // Short, fast recovery on the first few strides, extending as
        // the runner gains speed. Cadence differs across the crowd.
        // Keep the runner's preferred step length and carriage
        // consistent across changes of direction and speed.
        const double Carriage=FMath::Cos(1.71*PedestrianId);
        const double Cadence=1.+.073*FMath::Sin(2.4*PedestrianId);
        // The trunk prepares for a cut before the foot loads. Use the
        // change in pace still requested over the next support so that
        // the hips do not kick backwards on the first braking frame.
        const double BrakeEffort=FMath::Min(.94,BrakeRate*Grip/430.);
        const double Acceleration=FMath::Clamp((TargetSpeed-PreviousSpeed)/69.,-BrakeEffort,1.);
        const double Dash=FMath::SmoothStep(196.,377.,ApproachSpeed);
        const double Sprint=FMath::SmoothStep(381.,608.,ApproachSpeed);
        const V Timing=FMath::Lerp(Gait.At(FGait::Run,0,10),Gait.At(FGait::Dash,0,10),Sprint);
        const double Period=Timing.Y;
        const double Natural=FMath::Clamp(ApproachSpeed*Period,157.,352.);
        const double StrideCm=FMath::Lerp(FMath::Lerp(104.,169.,Run),Natural,Dash)/
            (Cadence*(1.+.21*H.OffBalance*FMath::Sin(PI*H.Stumble/.491)));

        H.Last=P;
        double Dist=V::Dist(P,Camera);
        if(Dist>5100) {H.Model->SetVisibility(false);H.HasPose=false;continue;}
        H.Model->SetVisibility(true);
        const bool TurnBack=Speed<22.&&(Watching||H.Hiding||Orders.Face||(H.Alarm>0&&H.Alarm<.41));
        // Look back over a shoulder. The feet only open partway to
        // the threat, ready to push in the escape direction. The spine
        // and neck complete the look without reversing the entire gait.
        const double ThreatYaw=Dir(H.Danger-P).Rotation().Yaw;
        auto Facing=H.Heading.Rotation();
        if(TurnBack) Facing.Yaw=FMath::FixedTurn(Facing.Yaw,ThreatYaw,85.);
        const FTransform OldFrame=H.Model->GetComponentTransform();
        // The pelvis must turn out of a startle under control. Snapping
        // to the escape heading also gave every ragdoll a false spin.
        const double TurnAngle=FMath::FindDeltaAngleDegrees(OldFrame.Rotator().Yaw,Facing.Yaw);
        const double TurnLeft=FMath::Abs(TurnAngle);
        if(H.HasPose) Facing.Yaw=FMath::FixedTurn(OldFrame.Rotator().Yaw,Facing.Yaw,Dt*(TurnBack?238.:312.-75.*Run));
        const double Pivot=H.HasPose?FMath::Abs(FMath::FindDeltaAngleDegrees(OldFrame.Rotator().Yaw,Facing.Yaw)):0.;
        // The inside foot bears weight as the outside foot steps around.
        // Continue through toe-off even if braking exhausts root travel.
        // Lift out of the turn over the last part of the arc, even
        // if the steering controller reaches the exact heading this tick.
        const double TurnEffort=Dt>0.?FMath::SmoothStep(24.,156.,Pivot/Dt)*FMath::SmoothStep(.0,56.,TurnLeft):0.;
        double Advance=FMath::Max(Travel/StrideCm,Pivot/162.);
        // A close running heel behind a walker calls for a shorter,
        // quicker catch. Return that lead over the following support.
        // The feet use the same phase for contact and swing.
        const double SinceStep=Time-H.HeardAt;
        const bool Listening=!H.Alarm&&!Watching&&!H.Hiding&&!H.Falling&&H.Stumble<=0.;
        const V SoundSide=Listening&&SinceStep<.87?Facing.UnrotateVector(H.HeardStep):V::ZeroVector;
        auto CatchLead=[](double Age){
            return FMath::SmoothStep(.13,.35,Age)*(1.-FMath::SmoothStep(.35,.57,Age));
        };
        const double Alert=Listening?FMath::SmoothStep(.13,.25,SinceStep):0.;
        const double Flinch=Alert*(1.-FMath::SmoothStep(.35,.57,SinceStep));
        // Continue through the next heel strike, even when the head
        // starts to turn back before the swinging boot comes down.
        const double SettleFoot=Alert*(1.-FMath::SmoothStep(.57,.87,SinceStep));
        const double SetFoot=SoundSide.Y*SettleFoot;
        // Keep the near shoulder and elbow clear while the shoe is
        // taking that step. The head can already look ahead again.
        const double Duck=Supported?SetFoot:SoundSide.Y*Flinch;
        if(Supported&&TurnEffort<=0.&&SoundSide.Y!=0.&&Dt>0.) {
            const double Extra=.044*FMath::Abs(SoundSide.Y)*(CatchLead(SinceStep)-CatchLead(SinceStep-Dt));
            Advance+=FMath::Clamp(Extra,-.36*Advance,.36*Advance);
        }
        if(PreviousSpeed==0.&&Speed>0.&&(!H.HasPose||Pivot<.1)) {
            // At rest the shoe is under the hip, already partway
            // through support. Choose phase from its actual position.
            const double Left=H.HasPose?(H.Plants[0]-P)|H.Heading:-3.;
            const double Right=H.HasPose?(H.Plants[1]-P)|H.Heading:-3.;
            const double LeadDistance=FMath::Max(Left,Right);
            const double Step=FMath::Clamp((17.8-LeadDistance)/StrideCm,.018,.28);
            H.Cycle=(FMath::FloorToDouble(H.Cycle/(2*PI))+(Right>Left?.5:0.)+Step)*2*PI;
        }
        if(Speed<30.&&TargetSpeed<=Speed&&H.HasPose&&Pivot<.1) {
            // Complete the swing even after the hips have stopped.
            const double StepPhase=FMath::Frac(H.Cycle/PI);
            if(StepPhase>.13) Advance=FMath::Max(Advance,FMath::Min((1.-StepPhase)*.5+.0001,Dt*1.72));
        }
        if(H.FirstStep!=INDEX_NONE) {
            const double Progress=(H.Cycle/PI-H.FirstStep)*.5;
            if(Progress>=1.) H.FirstStep=INDEX_NONE;
            else Advance=FMath::Max(Pivot/162.,Gait.AdvanceFromRest(Progress,Travel,StrideCm));
        }
        // A wall can arrest the chest between toe-off and heel strike.
        // Keep the landing rhythm only if the new pace already needs
        // continuous support. A glancing hit can leave a running flight.
        if(H.HasPose&&!Supported&&H.Stumble>0.&&!H.Falling&&Gait.Stance(Pace)>=.5) {
            const double ToHeel=(1.-FMath::Frac(H.Cycle/PI))*.5+.0001;
            Advance=FMath::Max(Advance,FMath::Min(ToHeel,PreviousSpeed*Dt/StrideCm));
        }
        H.Cycle+=Advance*(2*PI);
        FTransform Before[10];
        for(int i=0;i<10;i++) Before[i]=H.Bind[i]*OldFrame;
        // The collision capsule clears the kerb in a single sweep.
        // Transfer the elevation across the next support rather than
        // applying the entire step height to the hips in a frame.
        V PelvisBase=P-Up*88;
        if(H.HasPose&&Dt>0.) {
            const double OldLevel=OldFrame.GetLocation().Z;
            // The capsule can climb a kerb while both shoes are still
            // in flight. The take already carries the airborne pelvis.
            // Only a supporting sole can raise the underlying grade.
            double SupportedLevel=OldLevel;
            const double EaseGrade=1.-FMath::Exp(-7.6*Dt);
            double Follow=EaseGrade;
            for(int b=0;b<2;++b) if(H.Soles[b].Support.IsValid()) {
                const double Seat=H.Plants[b].Z-BootPivot*PedestrianHeight;
                if(Seat<=SupportedLevel) continue;
                SupportedLevel=Seat;
                // The support can end before the grade filter catches up.
                // Spend the remaining rise over the loaded part of the
                // stride so the hips do not dip after the shoe leaves.
                const double Last=FMath::Frac(1.+H.Cycle/(2.*PI)+.5*b-Advance);
                const double Left=H.Soles[b].Release-Last;
                Follow=Left>0.?FMath::Max(EaseGrade,FMath::Min(1.,Advance/Left)):EaseGrade;
            }
            const double Grade=FMath::Min(PelvisBase.Z,SupportedLevel);
            const double Blend=Grade>OldLevel?Follow:EaseGrade;
            PelvisBase.Z=OldLevel+FMath::Clamp((Grade-OldLevel)*Blend,-96.*Dt,91.*Dt);
        }
        H.Model->SetWorldLocationAndRotation(PelvisBase,Facing);
        auto& Pose=H.Bind;
        const double TravelFraction=FMath::Frac(H.Cycle/(2*PI));
        // A pivot is a short step under the body. Align the initial
        // drive to the first heel strike after leaving the crouch.
        if(H.Alarm&&PreviousSpeed<20.&&Speed>=20.&&H.Stumble<=0.) {
            // Keep the outside elbow driving back until the next heel
            // takes the load, even after the hips face the escape route.
            H.TurningStart=TurnLeft>28.;
            H.FirstStep=FMath::CeilToInt(H.Cycle/PI-.14);
            H.ToeLead=0.;
        }
        if(!H.Alarm||Speed<10.||H.Stumble>0.) H.FirstStep=INDEX_NONE;
        const double LaunchPhase=H.FirstStep==INDEX_NONE?1.:(H.Cycle/PI-H.FirstStep)*.5;
        const double StartDrive=FMath::SmoothStep(-.23,-.025,LaunchPhase)*(1.-FMath::SmoothStep(.69,1.,LaunchPhase));
        const double Effort=FMath::SmoothStep(0.,67.,Dt>0?Pace:double(Speed));
        const double Bank=LoadTime>0.?FMath::Clamp((Old^H.Heading).Z/LoadTime*.14*Run,-.36,.36):H.Bank;
        H.Bank=FMath::FInterpTo(H.Bank,Bank,Dt,9.);
        const double Lead=(PedestrianId&1)?1.:-1.;
        const double Startle=FMath::SmoothStep(.015,.26,double(H.Alarm))*(1.-FMath::SmoothStep(.36,.79,double(H.Alarm)));
        const double Settle=1.-FMath::SmoothStep(43.,149.,double(Speed));
        // A look over the shoulder, a recoil and taking cover are
        // different actions. Reserve the full brace for nearby danger.
        const double Proximity=1.-FMath::SmoothStep(216.,1140.,Away.Size2D());
        const double Reflex=.5+.5*FMath::Sin(2.396*PedestrianId-.97);
        const double Guarding=Orders.Cower>=0.f?Orders.Cower:H.Hiding?.62+.30*Reflex:
            Startle*(.24+.38*Reflex+.37*Proximity);
        H.Cower=FMath::Lerp(H.Cower,Guarding*Settle,1.-FMath::Exp(-(7.+4.*Reflex)*Dt));
        const double SinceHit=.491-H.Stumble;
        const double Shock=H.OffBalance*FMath::SmoothStep(.0,.079,SinceHit)*(1.-FMath::SmoothStep(.086,.308,SinceHit));
        const double Buckle=H.OffBalance*FMath::Sin(PI*FMath::Clamp(1.-H.Stumble/.491,.0,1.));
        // A hand can yield at the elbow. A shoulder collision instead
        // puts the body off its support line until the next free foot
        // catches the lateral motion. Use the actual impulse direction.
        const V KickSide=Facing.UnrotateVector(H.Rebound);
        const double Deflect=FMath::Min(1.,H.OffBalance*1.9)*(H.HandFirst?.42:1.);
        const double Recoil=Deflect*FMath::SmoothStep(.0,.072,SinceHit)*(1.-FMath::SmoothStep(.10,.295,SinceHit));
        const double RestPhase=Time*.328+PedestrianId*.317;
        const double Urgency=FMath::SmoothStep(95.,182.,ApproachSpeed);
        // A fleeing pedestrian drives the arms hard before reaching
        // sprint speed. Both takes share the same heel-strike phase.
        const double Pump=FMath::Lerp(Sprint,1.,(.4+.32*Carriage)*FMath::Clamp(double(H.Alarm),.0,1.));
        const double AlarmLean=(.069+.039*Carriage)*FMath::Clamp(double(H.Alarm),.0,1.);
        auto Running=[&](int Track,double Phase) {
            const bool UpperBody=FGait::UpperTrack(Track);
            V Value=FMath::Lerp(Gait.At(FGait::Run,Phase,Track),
                Gait.At(FGait::Dash,Phase,Track),UpperBody?Pump:Sprint);
            // Keep the rise and fall of the shoulders relative to the
            // pelvis. The additional lean under threat is a bias on
            // the captured spine, so it can still open on each push.
            if(Track==1) Value.Y+=AlarmLean;
            return Value;
        };
        // The outside heel can already be up while the inside foot
        // is still turning toward its first plant. Use the loaded
        // shoe's last solved roll to enter the arm drive. Both takes
        // share the toe release marker. Keep leg travel on its clock.
        double ToePhase=0.;
        auto ArmPhase=[&](double Step) {
            return FMath::Max(0.,Step)+H.ToeLead*(1.-FMath::SmoothStep(0.,.5,Step));
        };
        if(StartDrive>0.&&H.TurningStart&&LaunchPhase<.5) {
            const int OutsideFoot=1-(H.FirstStep&1);
            const double Release=Gait.At(FGait::Launch,0.,10).Z-.5;
            if(LaunchPhase<Release&&H.Soles[OutsideFoot].Support.IsValid()) {
                const double LiftAngle=Gait.At(FGait::Launch,Release,9).Z;
                const double Rolled=Release*FMath::SmoothStep(0.,LiftAngle,double(H.FootPitch[OutsideFoot]));
                H.ToeLead=FMath::Max(H.ToeLead,Rolled-FMath::Max(0.,LaunchPhase));
            }
            // A boot already rolling at heel strike has started the
            // opposing arm swing. Keep advancing through toe-off and
            // return that lead by the opposite heel, without a pause.
            ToePhase=ArmPhase(LaunchPhase);
        }
        auto Sample=[&](int Track) {
            const V Walk=Gait.At((PedestrianId&1)?FGait::Walk:FGait::SecondWalk,TravelFraction,Track);
            const V Stride=FMath::Lerp(Gait.At(FGait::Jog,TravelFraction,Track),Running(Track,TravelFraction),Dash);
            const V Moving=FMath::Lerp(Walk,Stride,Urgency);
            const V Step=StartDrive>0.?FMath::Lerp(Moving,Gait.FromRest(LaunchPhase,Track,H.FirstStep&1,H.TurningStart,ToePhase),StartDrive):Moving;
            return FMath::Lerp(Gait.At(FGait::Rest,RestPhase,Track),Step,Effort);
        };
        V Shift=Sample(0);
        // The start take already lowers the hips under load. Release
        // the additional crouch as the leg extends behind the body.
        const double LaunchLoad=StartDrive*FMath::SmoothStep(.04,.49,LaunchPhase);
        // The defensive crouch and the compression for takeoff use
        // the same knee travel. Adding them forced a deep squat and
        // an early upward snap as the runner was turning.
        const double PushOff=FMath::SmoothStep(.29,.54,double(H.Alarm))*(1.-FMath::SmoothStep(.57,.86,double(H.Alarm)));
        // The hands can rise to shield the face while the centre of
        // mass stays high enough for a forward step.
        const double Compression=FMath::Max((H.Hiding?.066:.032)*H.Cower,.027*PushOff);
        // The captured hips descend into toe-off. A second drop for
        // turning and crouching made them spring up while the knee
        // was still bent. Share the lowering already in this pose.
        const double Sink=.007*(1.-Dash)+Compression;
        const double ExtraCrouch=FMath::Max(0.,Sink*(1.-LaunchLoad)+StartDrive*FMath::Min(0.,Shift.Z));
        Shift.Z-=ExtraCrouch;
        Shift+=CrowdShift(H,Time);
        Shift.Y=.054*FMath::Tanh(Shift.Y/.054)-.043*H.StruckSide*Buckle;
        const double Braking=FMath::Clamp(-Acceleration,.0,1.);
        const double YieldSide=Supported?Duck*(1.-Run):0.;
        const double YieldStep=FMath::Abs(YieldSide);
        const double BrakeStep=FMath::Max(Braking*(1.-Run),YieldStep);
        const double WeightShift=(1.-Run)*FMath::Max(TurnEffort,Braking);
        Shift.Z-=.014*FMath::Max(WeightShift,BrakeStep)*(1.-H.Cower)*(1.-StartDrive);
        constexpr double BrakeReach=.038;
        Shift.X-=BrakeReach*BrakeStep;
        const double Drive=Effort*FMath::Clamp(Acceleration,.0,1.);
        // Let the leg bend under the load, then extend over the
        // rolling toe. A straight leg throughout stance reads as a
        // locked knee even when the sole has perfect ground contact.
        const double FootCycle=FMath::Frac(TravelFraction*2.);
        const double WeightOnLeg=FMath::SmoothStep(.0,.13,FootCycle)*(1.-FMath::SmoothStep(.20,.39,FootCycle));
        // On the scan the ground lock rolls a thicker boot about its
        // toe. Carry that rise into the hip before releasing support.
        const double ToeDrive=FMath::SmoothStep(.23,.44,FootCycle)*(1.-FMath::SmoothStep(.54,.79,FootCycle));
        // Carry the hips past the planted shoe as the heel comes
        // up. Driving only upwards doubles the bounce in the take.
        Shift.X+=.015*Dash*ToeDrive+.022*LaunchLoad;
        // Carry the advance of the rolling toe into the pelvis
        // through the second step, before the flight phase.
        Shift+=V(.037,0.,.015)*LaunchLoad*FMath::SmoothStep(.62,.80,LaunchPhase);
        // The captured swing already includes the vertical arc
        // after toe-off. Release the extra boot lift before its apex.
        const double LoadedToe=ToeDrive*(1.-FMath::SmoothStep(.49,.65,FootCycle));
        Shift.Z+=Dash*(.009*LoadedToe-.012*WeightOnLeg);
        Shift+=KickSide*(.053*Shock);
        // The leg yielding under a shoulder hit and the knee receiving
        // the next step share one compression. Release it as the foot
        // pushes off, even while the upper body is still recoiling.
        const double ImpactDip=FMath::Max(.053*Buckle,.038*Recoil);
        const double Unload=FMath::SmoothStep(.11,.26,FootCycle)*(1.-FMath::SmoothStep(.39,.57,FootCycle));
        Shift.Z-=ImpactDip*(1.-.86*Unload);
        // The launch take already carries the hips over the outside
        // shoe. Let the extra acceleration lean build with extension
        // of the driving leg, as it does for the rise out of the crouch.
        const double HipDrive=Drive*(1.-StartDrive+LaunchLoad);
        Shift.X+=(.031-.023*Dash)*HipDrive-.038*Buckle-.021*H.Cower;
        // Carry the pelvis inside the arc. On a bank the outside
        // leg has to reach across the bend as well as push behind.
        Shift.Y+=.072*H.Bank;
        const double HipYaw=Sample(10).X;
        const V Alignment=Sample(11);
        const FQuat HipTurn=FQuat(Up,HipYaw)*FQuat(V::ForwardVector,Alignment.Y);
        V HipShift[2];
        const FTransform& FrameOf=H.Model->GetComponentTransform();
        const FScan& BodyScan=LoadScan(H.Id)[0];
        const double Cruising=Gait.Stance(ApproachSpeed);
        // Keep both shoes down until the first heel lifts. The first
        // toe releases as the opposite heel arrives. Each subsequent
        // support period shortens as the runner builds up speed.
        const double ContactPhase=StartDrive>0.?FMath::Lerp(Cruising,Gait.At(FGait::Launch,LaunchPhase,10).Z,StartDrive):Cruising;
        const double PivotStep=(1.-Run)*TurnEffort;
        const bool TurningPush=H.TurningStart&&StartDrive>0.&&LaunchPhase<.5;
        const int DriveFoot=H.FirstStep&1;
        // Keep the same gravity-limited excursion through the landing.
        // A lower kerb can put the road beyond even a straight knee.
        const double VerticalSpeed=FMath::Sqrt(2.*Tune.Gravity*PedestrianHeight*.06);
        const double PriorHip=H.HasPose?Before[0].TransformPosition(Joints[0]).Z:PelvisBase.Z;
        const double Descent=(PriorHip-VerticalSpeed*Dt-PelvisBase.Z)/PedestrianHeight-Joints[0].Z;
        V Targets[2],Guide[2];
        double ToeLimit[2]{};
        double StepUp=0.,AheadGrade=-DBL_MAX;
        V TreadPlane[2]={Up,Up};
        for(int b=0;b<2;b++) {
            const int J=1+b*4;
            HipShift[b]=HipTurn.RotateVector(Flat(Joints[J]))-Flat(Joints[J]);
            const double Phase=FMath::Frac(TravelFraction+.5*b);
            // A braking runner can slow from sprint to jog in the
            // course of one contact. Extending an already loaded step
            // to the longer jog stance drags the hips down behind it.
            auto& Lock=H.Soles[b];
            const bool Touchdown=H.HasPose&&(Phase<Advance||(!Supported&&Phase<ContactPhase));
            if(Touchdown||!H.HasPose) Lock.Release=ContactPhase;
            const double Stance=FMath::Min(ContactPhase,Lock.Release);
            const double Swing=FMath::Clamp((Phase-Stance)/(1.-Stance),0.,1.);
            const V Ankle=Sample(4+b*4);
            Guide[b]=Sample(5+b*4);
            const double Heel=FMath::Max(.0,Ankle.Z)*Effort;
            const double Drag=FMath::Sin(PI*Swing)*Buckle;
            // Captured contact sets the heel position. The world holds
            // the shoe during support. Blend the flight to the measured
            // trajectory as the toe comes off, including on tight turns.
            V Foot(Ankle.X-.077*Drag,FMath::Lerp(Joints[J].Y,Ankle.Y,.86),BootPivot);
            // The root travels at gameplay speed. Align the recorded
            // heel strike with that distance so the hip can pass above
            // the plant and still reach the toe at release.
            const double SetHeel=Phase<Stance?Phase:Phase-1.;
            const double ReachAtHeel=StrideCm*(Stance*.236-SetHeel)/PedestrianHeight;
            const double Approach=FMath::SmoothStep(-.095,.0,SetHeel);
            Foot.X=FMath::Lerp(Foot.X,ReachAtHeel,Dash*Approach);
            const double Side=b?1.:-1.;
            // Pivot and braking share one lateral step. Adding a
            // separate width for each reaction forced the hips down.
            const double BraceWidth=FMath::Max(.023*PivotStep,.026*H.Cower);
            Foot.Y=Side*(FMath::Max(.034,Foot.Y*Side)+BraceWidth+.031*Drag+.038*Buckle);
            Foot.X+=Side*Lead*(.049*H.Cower+.033*PivotStep)*(1.-StartDrive);
            const double Cut=FMath::Clamp((Old^Wish).Z,-.68,.68)*Run;
            const double Outside=FMath::Max(0.,-Side*Cut);
            // A new route can ask for both braking and a turn in flight.
            // Move their combined width at the hip's free turn rate.
            // Only the braking reach beyond the current brace is extra.
            constexpr double CutArm=.082;
            double Splay=CutArm*Outside+FMath::Max(0.,.018*Braking-BraceWidth);
            if(H.HasPose&&Run>0.&&Phase>=Stance&&Advance>0.) {
                const double Delta=Splay-Lock.Splay;
                const double ToHeel=Advance/(1.-Phase+Advance);
                const double TravelLimit=CutArm*FMath::DegreesToRadians(H.LoadedTurnRate(1.f))*Dt;
                const double Reach=FMath::Max(TravelLimit,FMath::Abs(Delta)*ToHeel);
                Splay=Lock.Splay+FMath::Clamp(Delta,-Reach,Reach);
            }
            Lock.Splay=Splay;
            Foot.Y+=Side*(Splay+.042*FMath::Abs(H.Bank));
            // Put the outside heel ahead to take the braking impulse.
            // Shorten inside steps so the pelvis can pass the boot.
            Foot.X+=.039*Outside*Braking-.042*FMath::Max(0.,Side*Cut);
            // Load the front heel when braking. Shorten the trailing
            // stride rather than dropping the pelvis onto both knees.
            Foot.X+=.046*Braking*Effort*(1.-.56*Dash)*(1.-FMath::SmoothStep(.11,.37,Phase));
            // Aim a swinging foot toward the bearing it must support
            // halfway through the next plant. Once loaded, that shoe
            // stays where it landed even while the hips turn past it.
            const double Remaining=TurnAngle-FMath::Sign(TurnAngle)*Pivot;
            const double LeadAngle=PivotStep*FMath::Clamp(Remaining,-34.,34.);
            const double Prepare=Phase<Stance?1.:FMath::SmoothStep(.0,.63,Swing);
            const double FootLead=LeadAngle*Prepare;
            Foot=Foot.RotateAngleAxis(FootLead,Up);
            // A long stride rotated into a tight bend can aim the free
            // heel straight through the supporting ankle. Bring it around
            // the outside, then turn the shoe to match the exit heading.
            Foot.Y=Side*FMath::Max(Side*Foot.Y,.034+.026*PivotStep);
            // The first free shoe catches the sideways load. Take a
            // short step under the shoulder before resuming the stride.
            const double CatchStep=Deflect*(1.-FMath::SmoothStep(.159,.406,SinceHit));
            const double SideLoad=FMath::Max(0.,Side*KickSide.Y);
            // The outside step can already be wide from cornering.
            // Land under the displaced hip, then bring the heel in.
            const double CatchWidth=.052+.071*CatchStep*SideLoad;
            Foot.Y=Side*FMath::Lerp(Side*Foot.Y,CatchWidth,SideLoad*CatchStep);
            Foot.X*=1.-FMath::Min(.67,.49*Buckle+.39*CatchStep);
            // Catch the new weight closer to the hip. The loaded
            // shoe stays at its current point until it rolls off.
            // Catch the withdrawing pelvis. Shortening by a fraction
            // of the toe's lead can leave it farther ahead of the hip.
            if(Foot.X>0.) Foot.X=FMath::Max(0.,Foot.X-BrakeReach*YieldStep);
            // Place the free boot under the withdrawing hip. The
            // opposite shoe still limits how far the trailing foot
            // can follow, and the tread probe owns the new plant.
            Foot.Y-=PivotReach*YieldSide*Prepare;
            V Goal=FrameOf.TransformPosition(Foot);
            if(Lock.Support.IsValid()) H.Plants[b]=Lock.Support->GetComponentTransform().TransformPosition(Lock.Local);
            const bool Stepping=Effort>.07||Pivot>.15||Advance>.0001;
            const bool Plant=!Stepping||Phase<Stance;
            const bool WasLocked=Lock.Support.IsValid();
            FHitResult LandingSurface;
            const double PrepareLift=Touchdown?1.:FMath::SmoothStep(.46,.79,Swing);
            double TreadRise=0.;
            if(!Plant||!H.HasPose||!WasLocked) {
                if(WasLocked&&!Plant&&H.HasPose) H.TakeoffSeat=H.Plants[b]-Up*(BootPivot*PedestrianHeight);
                Lock.Support=nullptr;
                Lock.YieldTravel=0.;
                // The foot leaves support with very little horizontal
                // velocity. Let the heel rise before the lower leg swings
                // through. An immediate jump to the captured ankle path
                // pulled the toe forward along the pavement.
                const bool Trailing=H.HasPose&&!Plant&&LaunchPhase>=0.&&LaunchPhase<.5&&b!=(H.FirstStep&1);
                V Departure=H.Plants[b];
                if(!Plant&&H.HasPose&&Swing<.28) {
                    // The turning boot still leaves from its last toe
                    // contact. Account for the new yaw when blending
                    // from that point, before testing the arc and kerb.
                    if(Trailing&&WasLocked&&H.TurningStart) {
                        const double Yaw=ShoeHeading(H.FootYaw[b],Facing.Yaw+FootLead,Dt,false);
                        const double Roll=H.FootPitch[b];
                        Departure+=SolePivot(BodyScan,b,Roll,BodyScan.AnkleLift(b,Roll).X,H.FootYaw[b],Yaw);
                    }
                    const double SpeedUp=FMath::SmoothStep(.0,.28,Swing);
                    Goal=FMath::Lerp(Goal,Departure,FMath::Pow(FMath::Max(Dash,StartDrive)*(1.-SpeedUp),Dt*24.));
                }
                double ArcLimit=Dt*FMath::Lerp(309.,1310.,Urgency);
                if(Trailing) {
                    // The pivot leaves the trailing boot farther behind
                    // than the launch take. Carry that measured offset
                    // forward with the recorded ankle and spend it over
                    // this swing, ending at zero at heel strike.
                    const double PriorX=Gait.FromRest(LaunchPhase-Advance,4+4*b,H.FirstStep&1,H.TurningStart).X;
                    const double TrailError=OldFrame.InverseTransformPosition(Departure).X-PriorX;
                    auto Unspent=[&](double Until){return FMath::SmoothStep(.0,1.-Stance,Until);};
                    const double Offset=TrailError*Unspent(1.-Phase)/Unspent(1.-Phase+Advance);
                    const V Axis=FrameOf.GetUnitAxis(EAxis::X);
                    Goal+=Axis*(((FrameOf.TransformPosition(Foot)-Goal)|Axis)+Offset*PedestrianHeight);
                    // The ankle accelerates before the trunk. Allow its
                    // measured travel within the existing sprint bound.
                    ArcLimit=FMath::Clamp(V::Dist2D(Goal,H.Plants[b]),ArcLimit,1310.*Dt);
                }
                // On a slow cut, the hips can rotate past a loaded
                // heel. Carry the swinging boot around the other shoe
                // in world space before probing the tread at touchdown.
                if(H.HasPose&&H.Soles[1-b].Support.IsValid()&&Run<1.) {
                    const V Axis=FrameOf.GetUnitAxis(EAxis::Y)*Side;
                    const double Separation=(Goal-H.Plants[1-b])|Axis;
                    // Allow room for the pelvis between the boots.
                    // The pivot itself widens the stance further as
                    // the free heel comes down, before probing the tread.
                    double Width=14.;
                    if(TurningPush&&b==DriveFoot) {
                        const double Span=HipTurn.RotateVector(Joints[5]-Joints[1]).Y;
                        Width=FMath::Lerp(Width,Span*PedestrianHeight,Prepare*StartDrive);
                    }
                    Goal+=Axis*((1.-Run)*FMath::Max(0.,Width-Separation));
                    // A pivot sweeps the free shoe around the planted
                    // one even when the runner barely advances. Include
                    // that chord in the foot's travel, within its sprint limit.
                    const double TurnTravel=2.*FMath::Sin(.5*FMath::DegreesToRadians(Pivot))*
                        V::Dist2D(H.Plants[b],H.Plants[1-b]);
                    ArcLimit=FMath::Min(1310.*Dt,ArcLimit+TurnTravel);
                }
                auto Ground=Trace(Goal+Up*34,Goal-Up*76,0,H.Body);
                double Clearance=0.;
                // The scanned forefoot extends 17–19 cm from the ankle.
                // Probe it in flight. A rising step needs clearance before
                // the ankle reaches the vertical face. Set the ball down
                // on the tread with the heel still over the lower surface.
                if(Ground.bBlockingHit&&H.HasPose&&(Swing>.46||Touchdown)) {
                    const V Axis=Rot(0,Facing.Yaw+FootLead,0).Vector();
                    const double LeadCm=Touchdown?0.:FMath::Clamp((1.-Phase)*StrideCm*.51,0.,28.);
                    // Sweep the forefoot's width. A centre ray misses a
                    // boot grazing the kerb almost parallel to the road.
                    const V Probe=Goal+Axis*(11.+LeadCm);
                    const auto Tread=Trace(Probe+Up*36,Probe-Up*42,8.5f,H.Body);
                    const double Riser=Tread.ImpactPoint.Z-Ground.ImpactPoint.Z;
                    if(Tread.bBlockingHit&&!Tread.bStartPenetrating&&Riser>4.&&Riser<23.) {
                        const V Edge=Flat(Tread.Location-Tread.ImpactPoint);
                        const double Gap=Edge.Size();
                        if(Gap>1.&&((Edge|Axis)>-.62*Gap||Tread.ImpactNormal.Z<.55)) {
                            // Only the side of the shoe would touch.
                            // Place it beside the riser on the low side.
                            Goal+=Edge*((11.-Gap)*PrepareLift/Gap);
                        } else if(Tread.ImpactNormal.Z>.55) {
                            Goal+=Axis*(10.*PrepareLift);
                            if(Plant) Ground=Tread;
                            else Clearance=PrepareLift*(Riser+6.*(1.-FMath::SmoothStep(.82,1.,Swing)));
                        }
                    }
                    // When the ankle crosses first, the rear corner of
                    // a shoe angled across the kerb can still hang over
                    // the road. Find the riser from the scanned heel and
                    // finish the step along the shoe before taking load.
                    const auto& BootBox=BodyScan.Outsole[b];
                    if((Touchdown||Swing>.75)&&BootBox.IsValid&&Ground.IsValidBlockingHit()&&Riser<=1.&&
                       Ground.ImpactPoint.Z>PelvisBase.Z+4.&&Ground.ImpactPoint.Z<PelvisBase.Z+23.) {
                        const V Along=Rot(0.,ShoeHeading(H.FootYaw[b],Facing.Yaw,Dt,true),0.).Vector();
                        const V Across=Up^Along;
                        const V Inside=Ground.ImpactPoint-Up*2.;
                        double ForwardStep=0.;
                        for(double Y:{BootBox.Min.Y,BootBox.Max.Y}) {
                            const V Rear=Inside+(Along*BootBox.Min.X+Across*Y)*PedestrianHeight;
                            const auto Edge=Trace(Rear,Inside,0,H.Body);
                            const double Into=-(Edge.ImpactNormal|Along);
                            if(Edge.IsValidBlockingHit()&&Into>0.&&FMath::Abs(Edge.ImpactNormal.Z)<.25)
                                ForwardStep=FMath::Max(ForwardStep,(((Rear-Edge.ImpactPoint)|Edge.ImpactNormal)+.5)/Into);
                        }
                        // A diagonal approach needs more than the ankle
                        // to heel distance. Keep the extra reach within
                        // half a boot, and take it up before heel strike.
                        const double ExtraReach=.5*BootBox.GetSize().X*PedestrianHeight;
                        if(ForwardStep>0.&&ForwardStep<=ExtraReach+LeadCm) {
                            if(!Touchdown) ForwardStep*=FMath::SmoothStep(.46,.79,Swing);
                            const V ToeBed=Ground.ImpactPoint+Along*ForwardStep;
                            const auto Landing=Trace(ToeBed+Up*2.,ToeBed-Up*2.,0,H.Body);
                            if(Landing.IsValidBlockingHit()&&Landing.ImpactNormal.Z>.51) {
                                Goal+=Along*ForwardStep;
                                Ground=Landing;
                            }
                        }
                    }
                    // Stepping down, the toe and ankle can both clear the
                    // kerb while the back of the boot is still above it.
                    // Let the airborne heel finish clearing the lip before
                    // locking it to the lower tread, including on a turn.
                    if(Touchdown&&BootBox.IsValid&&Ground.IsValidBlockingHit()&&Riser<=1.) {
                        const double HeelRadius=PedestrianHeight*FMath::Sqrt(FMath::Square(BootBox.Min.X)+
                            FMath::Max(FMath::Square(BootBox.Min.Y),FMath::Square(BootBox.Max.Y)));
                        const V HeelGround=Ground.ImpactPoint;
                        const auto Lip=Trace(HeelGround+Up*(23.+HeelRadius),HeelGround,float(HeelRadius),H.Body);
                        const double Rise=Lip.ImpactPoint.Z-HeelGround.Z;
                        const V Margin=Flat(Lip.Location-Lip.ImpactPoint);
                        if(Lip.IsValidBlockingHit()&&Rise>4.&&Rise<23.&&(Margin|Axis)>0.) {
                            const V Clear=Margin.GetSafeNormal()*(HeelRadius+.24)-Margin;
                            const auto Landing=Trace(HeelGround+Clear+Up*23.,HeelGround+Clear-Up*4.,0,H.Body);
                            if(Landing.IsValidBlockingHit()&&Landing.ImpactNormal.Z>.51&&
                               FMath::Abs(Landing.ImpactPoint.Z-HeelGround.Z)<1.) {
                                Goal+=Clear;
                                Ground=Landing;
                            }
                        }
                    }
                }
                const bool HasTread=Ground.bBlockingHit&&Ground.ImpactNormal.Z>.51;
                if(HasTread) {
                    if(!Ground.bStartPenetrating) TreadRise=Ground.ImpactPoint.Z-PelvisBase.Z;
                    if(Swing>.46||Touchdown) AheadGrade=FMath::Max(AheadGrade,TreadRise);
                    Goal.Z=Ground.ImpactPoint.Z+BootPivot*PedestrianHeight+Clearance;
                }
                const double SeatZ=Goal.Z;
                if(H.HasPose) {
                    const V Arc=Goal-H.Plants[b];
                    // Limit the catch-up speed of a trailing foot. A
                    // pivot cannot snap a shoe across the body in a tick.
                    Goal=H.Plants[b]+Arc.GetClampedToMaxSize(ArcLimit);
                }
                // A shortened arc can leave the heel between treads.
                // Keep sweeping the descending sole until the foot
                // reaches the landing level and can actually take load.
                if(Plant&&HasTread&&FMath::IsNearlyEqual(Goal.Z,SeatZ)) {
                    Lock.Support=Ground.GetComponent();
                    Lock.Local=Lock.Support->GetComponentTransform().InverseTransformPosition(Goal);
                    TreadPlane[b]=Ground.ImpactNormal;
                    if(Touchdown) LandingSurface=Ground;
                }
                H.Plants[b]=Goal;
            }
            const double PivotLift=.047*FMath::Sin(PI*Swing)*(1.-Effort);
            const double ToeStand=FMath::SmoothStep(.22,.62,Phase)*(1.-FMath::SmoothStep(.64,.94,Phase));
            const double Tuck=FMath::Max(PivotStep,(1.-Effort)*(Stepping?1.:0.));
            const double Press=FMath::SmoothStep(.08,.27,Phase)*(1.-FMath::SmoothStep(.32,.54,Phase));
            // The take already includes heel rise and full knee
            // recovery. Let the sole rock over the measured contact.
            double Measured=Guide[b].Z+.59*ToeStand*Tuck+.27*Drive*Press*(1.-Dash);
            // The straight take starts with level heels. A pivot has
            // already left the outside boot behind the hip. Carry that
            // leg angle over its toe as the turn ends, then yield to
            // the captured ankle over the same early swing as the lock.
            if(H.HasPose&&H.TurningStart&&StartDrive>0.&&LaunchPhase<.5&&b!=(H.FirstStep&1)&&Swing<.28) {
                const V LoadedLeg=Joints[J]+Shift+HipShift[b]-FrameOf.InverseTransformPosition(H.Plants[b]);
                const V SoleHeading=Rot(0,H.FootYaw[b]-Facing.Yaw,0.).Vector();
                const double Trail=LoadedLeg|SoleHeading;
                if(Trail>0.&&LoadedLeg.Z>0.) {
                    const double RollOff=FMath::Atan2(Trail,LoadedLeg.Z);
                    Measured+=FMath::Max(0.,RollOff-Measured)*StartDrive*(1.-FMath::SmoothStep(.0,.28,Swing));
                }
            }
            const double Angle=FMath::Clamp(Measured,-HeelSteps*ShoeIncrement,ToeSteps*ShoeIncrement);
            const double RollSpeed=9.+7.*Dash;
            double NextPitch=FMath::FInterpConstantTo(H.FootPitch[b],Angle,Dt,RollSpeed);
            if(H.HasPose&&Lock.Support.IsValid()&&NextPitch<0.&&BodyScan.Outsole[b].IsValid) {
                // A heel strike needs a tread under the low point. On
                // a narrow lip roll toward flat over the bearing ball.
                // TurnShoe keeps this station fixed on a planted pivot.
                const double Yaw=WasLocked?H.FootYaw[b]:ShoeHeading(H.FootYaw[b],Facing.Yaw,Dt,true);
                const V Axis=Rot(0.,Yaw,0.).Vector();
                auto OnTread=[&](double Station) {
                    const V At=H.Plants[b]+(Axis*Station-Up*BootPivot)*PedestrianHeight;
                    const auto Hit=Trace(At+Up*2.,At-Up*2.,0,H.Body);
                    return Hit.IsValidBlockingHit()&&Hit.ImpactNormal.Z>.51;
                };
                const double Rear=BodyScan.AnkleLift(b,NextPitch).X+SoleStation(BodyScan,b,NextPitch);
                if(!OnTread(Rear)&&OnTread(BodyScan.Outsole[b].Max.X*.5))
                    NextPitch=FMath::FInterpConstantTo(H.FootPitch[b],0.,Dt,RollSpeed);
            }
            const double HeldYaw=H.FootYaw[b],HeldPitch=H.FootPitch[b];
            H.FootPitch[b]=NextPitch;
            if(!H.HasPose) H.FootYaw[b]=Facing.Yaw;
            const double FaceShoe=Facing.Yaw+(Lock.Support.IsValid()?0.:FootLead);
            const FVector2D Lift=H.TurnShoe(BodyScan,b,FaceShoe,Dt,H.HasPose&&WasLocked);
            // The stance may spend only the roll left under the same
            // angular speed limit. Keep the existing pivot on a yawing sole.
            if(H.HasPose&&WasLocked&&Lock.Support.IsValid()&&NextPitch>0.&&Dash>0.&&
               StartDrive<=0.&&H.Stumble<=0.&&!H.Falling&&H.FootYaw[b]==HeldYaw)
                ToeLimit[b]=FMath::Min(ToeSteps*ShoeIncrement,HeldPitch+RollSpeed*Dt);
            double RecoveryLift=Heel*(1.-.69*Drag)+PivotLift;
            if(H.HasPose&&!Plant&&FMath::Abs(TreadRise)<23.) {
                // The free heel travels with the hips until the toe climbs
                // or the heel approaches the lower tread. Subtract only
                // the grade already in the arc, leaving edge clearance intact.
                const double InArc=H.Plants[b].Z-BootPivot*PedestrianHeight-PelvisBase.Z;
                const double GradeRise=FMath::Clamp(InArc,FMath::Min(0.,TreadRise),FMath::Max(0.,TreadRise));
                const double FreeSwing=GradeRise>0.?1.-PrepareLift:FMath::SmoothStep(.0,.28,Swing)*(1.-Approach);
                RecoveryLift-=GradeRise*FreeSwing/PedestrianHeight;
            }
            const double LiftOff=Lock.Support.IsValid()?Lift.Y:FMath::Max(Lift.Y,RecoveryLift);
            const double Rock=Lift.X*(1.-FMath::SmoothStep(.0,.37,Swing));
            const V ShoeAxis=Rot(0,H.FootYaw[b]-Facing.Yaw,0).Vector();
            Targets[b]=FrameOf.InverseTransformPosition(H.Plants[b])+Up*LiftOff+ShoeAxis*Rock;
            if(LandingSurface.bBlockingHit) {
                const double LandingLimit=H.HipLimit(b,Targets[b],Shift+HipShift[b])-HipShift[b].Z;
                if(!Supported&&Dt>0.&&LandingLimit<Descent) {
                    // Finish descending at full extension. Until the shoe
                    // reaches the next surface it cannot brake or steer.
                    Targets[b].Z+=Descent-LandingLimit;
                    Shift.Z=FMath::Min(Shift.Z,Descent);
                    Lock.Support.Reset();
                } else {
                    Footfall(LandingSurface.ImpactPoint,LandingSurface.GetComponent(),true,.62f+.38f*Run);
                    if(Pace>260.&&H.Stumble<=0.) HearStep(H,LandingSurface.ImpactPoint,Flat(H.WalkStep)/Dt);
                    for(auto& Flow:Bursts) Flow.Footprint(LandingSurface.ImpactPoint,FrameOf.GetUnitAxis(EAxis::X)*Speed,9.f);
                }
            }
            // A pivot can sweep a rising shoe sideways across a kerb.
            // Sample the rolled tread after yaw and heel lift, before IK.
            if(!Lock.Support.IsValid()&&!Plant&&Swing<.46&&H.HasPose) {
                const V AnkleAt=FrameOf.TransformPosition(Targets[b]);
                const V Axis=Rot(0,H.FootYaw[b],0).Vector();
                const double SoleZ=AnkleAt.Z-(Lift.Y+BootPivot)*PedestrianHeight;
                const double Pitch=H.FootPitch[b];
                const double Toe=PedestrianHeight*(.098*FMath::Cos(Pitch)-BootPivot*FMath::Sin(Pitch));
                const V Check=AnkleAt+Axis*Toe;
                const auto Edge=Trace(Check+Up*29.,Check-Up*48.,8.f,H.Body);
                if(Edge.bBlockingHit&&!Edge.bStartPenetrating&&Edge.ImpactNormal.Z>.16) {
                    const double Rise=Edge.ImpactPoint.Z-SoleZ;
                    if(Rise>0.&&Rise<23.) Targets[b].Z+=(Rise+.24)/PedestrianHeight;
                }
            } else if(!Lock.Support.IsValid()&&H.HasPose&&BodyScan.Outsole[b].IsValid) {
                // On descent the forefoot can already be over the
                // road while the heel still crosses the high kerb.
                // Sweep the pitched outsole down to the requested pose.
                const V AnkleAt=FrameOf.TransformPosition(Targets[b]);
                const double TreadZ=H.Plants[b].Z-BootPivot*PedestrianHeight;
                if(AnkleAt.Z-(Lift.Y+BootPivot)*PedestrianHeight<TreadZ+23.) {
                    const auto& Sole=BodyScan.Outsole[b];
                    const FQuat Roll=FQuat(Up,FMath::DegreesToRadians(H.FootYaw[b]))*FQuat(V::RightVector,H.FootPitch[b]);
                    const V Centre=AnkleAt+Roll.RotateVector(Sole.GetCenter()*PedestrianHeight);
                    FCollisionQueryParams Query;
                    Query.AddIgnoredComponent(H.Body);
                    FHitResult Edge;
                    if(World->SweepSingleByChannel(Edge,Centre+Up*23.,Centre,Roll,ECC_Visibility,
                        FCollisionShape::MakeBox(Sole.GetExtent()*PedestrianHeight),Query)&&Edge.IsValidBlockingHit()&&
                       Edge.ImpactNormal.Z>.51&&Edge.ImpactPoint.Z>TreadZ+1.&&Edge.ImpactPoint.Z<TreadZ+23.)
                        Targets[b].Z+=(Edge.Location.Z-Centre.Z+.24)/PedestrianHeight;
                }
            }
            const double Load=Lock.Support.IsValid()?FMath::SmoothStep(.0,.63,Phase/Stance):
                (Swing>0.&&H.HasPose?1.-FMath::SmoothStep(.0,.28,Swing):0.);
            if(Load>0.) {
                // In early flight the ankle can already be over a new
                // surface. Carry only the lift earned on the last step.
                const V Support=Lock.Support.IsValid()?H.Plants[b]-Up*(BootPivot*PedestrianHeight):
                    Before[0].TransformPosition(Joints[0])-Up*((Joints[0].Z+Shift.Z)*PedestrianHeight);
                const double TreadHeight=FMath::Min(Support.Z,H.Plants[b].Z-BootPivot*PedestrianHeight);
                StepUp=FMath::Max(StepUp,FMath::Clamp(TreadHeight-PelvisBase.Z-1.,0.,20.)*Load);
            }
        }
        // Withdraw from the remembered footfall. A planted shoe can
        // take a lateral shift. The shoulder can duck sooner, even
        // when the shoe on the far side is still in swing.
        double AcrossStep=FMath::Clamp(-WeightShift*FMath::Sin(H.Cycle)-SetFoot,-1.,1.);
        if(TurningPush&&LaunchPhase>=0.&&H.Soles[DriveFoot].Support.IsValid()) {
            // The hips are already below the filmed pose at heel strike.
            // Carry that offset through the remaining recorded descent,
            // spending it as the loaded knee bends toward handoff.
            const double HeelZ=Gait.At(FGait::Launch,0.,0).Z;
            const double NextZ=Gait.At(FGait::Launch,.5,0).Z;
            if(HeelZ>NextZ&&Sink+HeelZ>0.) {
                const double HipZ=Gait.At(FGait::Launch,LaunchPhase,0).Z;
                const double LeftToBend=FMath::Clamp((HipZ-NextZ)/(HeelZ-NextZ),0.,1.);
                Shift.Z-=FMath::Max(0.,(Sink+HeelZ)*LeftToBend*StartDrive-ExtraCrouch);
            }
            // Steering ends before the leg finishes its push. Follow
            // only the extra lateral reach of the actual planted boot
            // relative to the take, using the same traction and damping.
            const double Side=DriveFoot?1.:-1.;
            const double Recorded=Gait.FromRest(LaunchPhase,4+4*DriveFoot,DriveFoot!=0,true).Y;
            const double Extra=Side*(Targets[DriveFoot].Y-Recorded)/PivotReach;
            if(Extra>0.) AcrossStep=Side*FMath::Max(Side*AcrossStep,FMath::Min(1.,Extra));
        }
        Shift.Y+=H.LoadPivot(AcrossStep,Targets[0].Y-Shift.Y,Targets[1].Y-Shift.Y,Tune.Gravity*Grip,Dt);
        // Drive up through the loaded leg while the pelvis catches
        // up with the new grade. Both legs still constrain the reach.
        Shift.Z+=StepUp/PedestrianHeight;
        // Joint speed is at mid-spine. Remove chest rotation to
        // measure the hip velocity in flight and on the next catch.
        const V SpineArm=Before[0].TransformVector((TipOf(0)-Joints[0])*.5);
        const double LiftSpeed=H.JointSpeed[0].Z-(H.Spin[0]^SpineArm).Z;
        if(H.HasPose&&Dt>0.) {
            Shift.Z=FMath::Max(Shift.Z,Descent);
            // The flat run take can arrest a kerb push while both
            // boots are in flight. Carry the actual lift to the high
            // tread under gravity.
            if(!Supported&&!H.Falling&&H.Stumble<=0.) {
                const bool Rise=AheadGrade>4.&&AheadGrade<23.;
                // On the way down the level take must not arrest the hip
                // until a shoe actually catches the lower tread.
                const bool Descend=Dash>0.&&LiftSpeed<0.&&AheadGrade< -1.&&AheadGrade> -23.&&
                    !H.Soles[0].Support.IsValid()&&!H.Soles[1].Support.IsValid();
                if(Rise||Descend) {
                    const double Coasting=PriorHip+(LiftSpeed-Tune.Gravity*Dt)*Dt;
                    const double FreeZ=(Coasting-PelvisBase.Z)/PedestrianHeight-Joints[0].Z;
                    Shift.Z=Rise?FMath::Max(Shift.Z,FreeZ):FMath::Max(Descent,FMath::Min(Shift.Z,FreeZ));
                }
            }
        }
        // A long outside step can pull one socket below the captured
        // pelvis. Let the belt roll before lowering the free hip too.
        // Use only the swing leg's spare reach and the current bank.
        double RollToSeat=0.;
        const int OuterLeg=H.Bank<0.;
        if(H.HasPose&&Dash>0.&&H.Bank!=0.&&H.Soles[OuterLeg].Support.IsValid()&&
           !H.Soles[1-OuterLeg].Support.IsValid()&&!H.Falling&&H.Stumble<=0.) {
            auto SocketLimit=[&](int b) {
                return H.HipLimit(b,Targets[b],Shift+HipShift[b])-HipShift[b].Z;
            };
            const double Gap=FMath::Min(Shift.Z,SocketLimit(1-OuterLeg))-SocketLimit(OuterLeg);
            if(Gap>0.) {
                const double Width=Joints[5].Y-Joints[1].Y;
                RollToSeat=FMath::Sign(H.Bank)*FMath::Min(FMath::Abs(H.Bank),FMath::Atan2(Gap,Width));
            }
        }
        // Follow the step clock, including release into flight. Most
        // of a correction unwinds in the time of one support phase.
        if(!H.HasPose||Dash<=0.) H.HipBank=0.;
        else if(H.HipBank!=0.||RollToSeat!=0.) {
            H.HipBank=FMath::Lerp(Dash*(1.-StartDrive)*RollToSeat,H.HipBank,FMath::Exp(-3.*Advance/Cruising));
            if(FMath::IsNearlyZero(H.HipBank)) H.HipBank=0.;
        }
        if(H.HipBank!=0.) {
            const FQuat Tilted=HipTurn*FQuat(V::ForwardVector,H.HipBank);
            for(int b=0;b<2;++b) {
                const V Socket=Flat(Joints[1+b*4]);
                HipShift[b]=Tilted.RotateVector(Socket)-Socket;
            }
        }
        for(int b=0;b<2;b++) {
            if(!H.Soles[b].Support.IsValid()) continue;
            auto Ceiling=[&](V At){return H.HipLimit(b,At,Shift+HipShift[b])-HipShift[b].Z;};
            double Cap=Ceiling(Targets[b]);
            // Extend over the loaded toe before lowering the whole pelvis.
            // Use the scanned rolling arc, then recheck the actual reach.
            const double Roll=H.FootPitch[b];
            if(Cap<Shift.Z&&ToeLimit[b]>Roll&&!H.Soles[1-b].Support.IsValid()) {
                const V Axis=Rot(0.,H.FootYaw[b],0.).Vector();
                const V Along=FrameOf.InverseTransformVectorNoScale(Axis);
                const auto Rock=BodyScan.AnkleLift(b,Roll);
                auto Rolling=[&](double Angle) {
                    const auto Delta=BodyScan.AnkleLift(b,Angle)-Rock;
                    return Targets[b]+Along*Delta.X+Up*Delta.Y;
                };
                const double Gain=Ceiling(Rolling(ToeLimit[b]))-Cap;
                if(Gain>0.&&((Joints[1+4*b]+Shift+HipShift[b]-Targets[b])|Along)>0.) {
                    const double Angle=FMath::Lerp(Roll,ToeLimit[b],FMath::Min(1.,(Shift.Z-Cap)/Gain));
                    const V Rolled=Rolling(Angle);
                    const double NewCap=Ceiling(Rolled);
                    const double Station=BodyScan.AnkleLift(b,Angle).X+SoleStation(BodyScan,b,Angle);
                    const V At=H.Plants[b]+(Axis*Station-Up*BootPivot)*PedestrianHeight;
                    const auto Hit=Trace(At+Up*2.,At-Up*2.,0,H.Body);
                    if(Hit.IsValidBlockingHit()&&Hit.GetComponent()==H.Soles[b].Support.Get()&&
                       Hit.ImpactNormal.Z>.51&&FMath::Abs(Hit.ImpactPoint.Z-At.Z)<1.&&NewCap>Cap) {
                        H.FootPitch[b]=Angle;
                        Targets[b]=Rolled;
                        Cap=NewCap;
                    }
                }
            }
            Shift.Z=FMath::Min(Shift.Z,Cap);
        }
        const double RequestedHip=Shift.Z;
        // Toe-off removes the height constraint from the planted leg.
        // Climbing a kerb must not spend that entire clearance at once.
        // Limit the upward drive to a running hop of 6% of body height.
        if(H.HasPose&&Dt>0.) {
            const double RiseLimit=(PriorHip+VerticalSpeed*Dt-PelvisBase.Z)/PedestrianHeight-Joints[0].Z;
            Shift.Z=FMath::Min(Shift.Z,RiseLimit);
        }
        Shift.Z=FMath::Max(-.192,Shift.Z);
        const V Angles=Sample(1);
        const double RelativeYaw=FMath::FindDeltaAngleDegrees(Facing.Yaw,ThreatYaw);
        const double DangerAngle=FMath::DegreesToRadians(RelativeYaw);
        // Keep the threat in peripheral vision during the sidestep.
        // Look back to the route as it passes behind the shoulder.
        const double Glance=SeesHunter?Run*(1.-FMath::SmoothStep(1110.,1320.,Away.Size2D()))*
            (1.-FMath::SmoothStep(99.,143.,FMath::Abs(RelativeYaw))):0.;
        const double Attention=H.Hiding?1.:FMath::Max(Glance,1.-FMath::SmoothStep(.31,.77,double(H.Alarm)));
        const bool CanLook=H.Alarm>0.&&!Watching&&!H.Hiding&&H.Stumble<=0.&&Glance<=0.;
        if(!CanLook&&H.PassingLook.IsZero()) H.PassingPeer=INDEX_NONE;
        FVector2D Passing=CanLook&&
            H.PassingPeer!=INDEX_NONE?PassingGlance(H,P,Facing,Angles.Z)*(Run*(1.-Attention)):FVector2D::ZeroVector;
        if(Flinch>0.||Duck!=0.) {
            const auto Turn=PassingTurn(FMath::Atan2(SoundSide.Y,SoundSide.X),Angles.Z,H.HeardStep.Size());
            // The head can look ahead again while the shoulder is
            // still turning past the loaded shoe.
            Passing.X=Turn.X*Flinch;
            Passing.Y=Turn.Y*(Supported?SettleFoot:Flinch);
        }
        // If the advancing shoulder is already facing the animal,
        // leave more of the remaining turn to the neck.
        const double ShoulderLook=((Watching||H.Alarm>0.)?
            (1.-FMath::SmoothStep(.3,.72,double(H.Alarm)))*Settle*FMath::Clamp(DangerAngle*.32,-.41,.41)
            +PassingTurn(DangerAngle,Angles.Z,Glance).Y:0.)+Passing.Y+.19*Duck;
        // Stride stores the line between the upper arms. The upper
        // spine carries 82% of its turn from the hips in a run, 80%
        // in a turning start and 73% in a straight start. Leave the
        // remaining arc to the clavicles as the first heel comes down.
        const double ShoulderShare=FMath::Lerp(.18*Dash,H.TurningStart?.20:.27,StartDrive);
        const double Clavicle=ShoulderShare*(Angles.Z-HipYaw);
        // All moving takes include the opposing hip and shoulder
        // lines in the travel frame. Apply the chest bearing once.
        const double Twist=Angles.Z+ShoulderLook
            +Lead*.141*H.Cower+H.StruckSide*.34*Buckle+
            H.HitTurn*(.61*Shock+.45*Recoil);
        const double BendRate=FMath::Lerp(11.,35.,FMath::Clamp(Buckle+Shock,.0,1.));
        double LandingPitch=0.;
        // Match the incoming velocity without an instantaneous braking
        // force on first touch. Load builds through knee flexion and
        // releases at toe-off with no remaining offset or speed.
        auto Flex=[](double U) {return U*FMath::Square(1.-U)*(1.+2.*U);};
        double YieldCm=0.,LoadArm=0.;
        double ReboundLimit=DBL_MAX,PeakBend=0.;
        if(H.HasPose&&Dt>0.&&Dash>0.&&!H.Falling&&H.Stumble<=0.) {
            for(int b=0;b<2;++b) if(auto* Tread=H.Soles[b].Support.Get()) {
                auto& Shoe=H.Soles[b];
                const double Phase=FMath::Frac(TravelFraction+.5*b);
                const double Off=FMath::Min(ContactPhase,Shoe.Release);
                // The take already carries a level landing. Only the
                // lower loaded tread can catch the remaining descent.
                const V Seat=H.Plants[b]-Up*(BootPivot*PedestrianHeight);
                // A step along a continuous slope changes elevation without
                // a drop. Only the rise of the old seat above the new tread
                // plane can add to the landing, bounded by the actual fall.
                const double RemainingGrade=OldFrame.GetLocation().Z-Seat.Z;
                double Drop=RemainingGrade;
                if(!Supported&&H.TakeoffSeat.IsSet()) {
                    const V Fall=H.TakeoffSeat.GetValue()-Seat;
                    Drop=FMath::Min(Fall.Z,(Fall|TreadPlane[b])/TreadPlane[b].Z);
                }
                if(RemainingGrade>1.&&RemainingGrade<23.&&Drop>1.&&Drop<23.) {
                    const double TreadSpeed=Tread->IsSimulatingPhysics()?
                        Tread->GetPhysicsLinearVelocityAtPoint(Seat).Z:Tread->GetComponentVelocity().Z;
                    const double Closing=FMath::Clamp(TreadSpeed-LiftSpeed,0.,FMath::Sqrt(2.*Tune.Gravity*(Drop-1.)));
                    // For a uniform spine rotating about its base, I/m is
                    // 4/3 times the squared distance to its centre. Let
                    // the rib damper absorb this pitch rate through stance.
                    const double LeanArm=FMath::Max(0.,SpineArm|Facing.Vector());
                    const double Rate=.75*Closing*LeanArm/FMath::Max(1.,SpineArm.SizeSquared());
                    LandingPitch=FMath::Max(LandingPitch,Dash*Rate/BendRate);
                    // Clamp the peak travel to the physical step down.
                    // Flex' = (u-1)(8u²-u-1).
                    if(!Supported&&Advance>0.&&Closing>0.) {
                        Shoe.YieldStart=FMath::Max(0.,Phase-Advance);
                        const double Duration=(Off-Shoe.YieldStart)*Dt/Advance;
                        const double Peak=(1.+FMath::Sqrt(33.))/16.;
                        Shoe.YieldTravel=Dash*FMath::Min(Closing*Duration,Drop/Flex(Peak));
                    }
                }
                if(Shoe.YieldTravel>0.&&Off>Shoe.YieldStart) {
                    const double U=FMath::Clamp((Phase-Shoe.YieldStart)/(Off-Shoe.YieldStart),0.,1.);
                    const double Give=Shoe.YieldTravel*Flex(U);
                    if(Give>YieldCm) {
                        YieldCm=Give;
                        // The recorded uphill drive and a compressed knee
                        // cannot extend the same leg twice. During recovery
                        // the foot can return only the bend it has released.
                        const double Peak=(1.+FMath::Sqrt(33.))/16.;
                        PeakBend=Shoe.YieldTravel*Flex(Peak);
                        ReboundLimit=DBL_MAX;
                        if(U>Peak) {
                            const double Earlier=FMath::Max(Peak,U-Advance/(Off-Shoe.YieldStart));
                            double Freed=Shoe.YieldTravel*Flex(Earlier)-Give;
                            // The knee reaches its fastest extension where
                            // Flex'' vanishes. As it slows, the loaded toe
                            // can still drive the ankle up. Count the larger
                            // lift over the overlapping part of the step.
                            if(U>.75&&U>Earlier) {
                                const int Shin=2+4*b;
                                const double OldAnkle=Before[Shin].TransformPosition(TipOf(Shin)).Z;
                                const double RollRise=FrameOf.TransformPosition(Targets[b]).Z-OldAnkle;
                                const double Late=(U-FMath::Max(.75,Earlier))/(U-Earlier);
                                Freed+=Late*FMath::Max(0.,RollRise-Freed);
                            }
                            const double Lowest=RequestedHip-PeakBend/PedestrianHeight;
                            const double Reach=(PriorHip+Freed-PelvisBase.Z)/PedestrianHeight-Joints[0].Z;
                            ReboundLimit=FMath::Max(Lowest,Reach);
                        }
                        LoadArm=(Seat-FrameOf.TransformPosition(Joints[0]+Shift))|FrameOf.GetUnitAxis(EAxis::Y);
                    }
                }
            }
        }
        if(H.Soles[0].Support.IsValid()||H.Soles[1].Support.IsValid()||
           !H.HasPose||Dash<=0.||H.Falling||H.Stumble>0.) H.TakeoffSeat.Reset();
        // A lower landing drives the ribs over the loaded hip. Use
        // only the descent the knee can actually absorb. The lateral
        // lever changes sign at the centre of mass, so crossing steps
        // and centred steps cannot inherit a fixed left or right lean.
        double LandingRoll=0.;
        if(YieldCm>0.) {
            // PriorHip already contains the last bend. Apply the stroke
            // to the requested pose, then spend only the part still
            // missing after the limit on hip recovery.
            const double LoadedHip=FMath::Min(RequestedHip-YieldCm/PedestrianHeight,ReboundLimit);
            const double Give=FMath::Max(.0,Shift.Z-FMath::Max3(Descent,-.192,LoadedHip));
            Shift.Z-=Give;
            // Keep the ribs over the loaded hip through the part of
            // the bend already supplied by the vertical speed limit.
            const double KneeTravel=FMath::Min(PeakBend,FMath::Max(.0,RequestedHip-Shift.Z)*PedestrianHeight);
            LandingRoll=.75*KneeTravel*LoadArm/FMath::Max(1.,SpineArm.SizeSquared());
            if(Review&&PedestrianId==FollowPedestrian())
                UE_LOG(LogTemp,Display,TEXT("Landing load %.3f id %d phase %.4f foot %d%d descent %.3f travel %.3f give %.3f roll %.4f"),
                    Time,PedestrianId,TravelFraction,int(H.Soles[0].Support.IsValid()),int(H.Soles[1].Support.IsValid()),
                    -LiftSpeed,YieldCm,Give*PedestrianHeight,FMath::RadiansToDegrees(LandingRoll));
        }
        const double Pitch=Angles.Y+.117*LaunchLoad*FMath::SmoothStep(.38,.75,LaunchPhase)
            +.082*Acceleration*Effort+.21*H.Cower+.39*Buckle+.104*PushOff+LandingPitch+CrowdPitch(H);
        // Roll away at contact. Recover over the catching foot a beat
        // later. A hit from behind pitches the chest forward instead.
        const double YieldRoll=.24*Duck;
        const double Roll=Angles.X-H.Bank+.19*H.StruckSide*Buckle-.43*KickSide.Y*Recoil+YieldRoll;
        auto RibRotation=[](V A) {
            return FQuat(Up,A.Z)*FQuat(V::ForwardVector,A.X)*FQuat(V::RightVector,A.Y);
        };
        // Capture pitch and roll describe the hip-to-socket midline
        // in the frame of the full shoulder turn. Divide the twist
        // around that leaning line, keeping both endpoints in place.
        const FQuat SocketTurn(Up,Clavicle);
        const FQuat Desired=RibRotation(V(Roll,Pitch+.28*KickSide.X*Recoil,Twist))*SocketTurn.Inverse();
        // Advance the shoulders by the same measured stride as the
        // pelvis. Damp the residual lean and recoil, not the stride.
        FQuat Torso=Desired;
        if(H.HasPose) {
            FQuat Prior=Pose[0].GetRotation();
            // The shoe already resolved last frame's knee travel.
            // Remove its roll before advancing the captured stride so
            // the rib damper only carries lean and recoil across steps.
            if(H.TreadRoll!=0.) Prior=FQuat(V::ForwardVector,-H.TreadRoll)*Prior;
            // Use the same turn as the driving arm. Before cruising
            // speed the start take supplies the entire rib advance.
            // Leave steering, the look back and the crouch to damping.
            const double Starting=H.TurningStart&&LaunchPhase>=Advance?StartDrive:0.;
            if(Starting>0.&&Advance>0.) {
                auto RibYaw=[&](double Step) {
                    const double Socket=Gait.FromRest(Step,1,DriveFoot!=0,true,ArmPhase(Step)).Z;
                    const double Belt=Gait.FromRest(Step,10,DriveFoot!=0,true).X;
                    return FMath::Lerp(Socket,Belt,ShoulderShare);
                };
                const double Delta=RibYaw(LaunchPhase)-RibYaw(LaunchPhase-Advance);
                Prior=FQuat(Up,Delta*Starting)*Prior;
            }
            const double RunningWeight=Dash*(1.-Starting);
            if(RunningWeight>0.&&Advance>0.) {
                auto RibAt=[&](double Phase) {
                    const V A=Running(1,Phase);
                    const double ShareTurn=ShoulderShare*(A.Z-Running(10,Phase).X);
                    return RibRotation(A)*FQuat(Up,-ShareTurn);
                };
                const FQuat Last=RibAt(1.+TravelFraction-FMath::Frac(Advance));
                const FQuat Now=RibAt(TravelFraction);
                Prior=FQuat::Slerp(Last,Now,RunningWeight)*Last.Inverse()*Prior;
            }
            const double Response=1.-FMath::Exp(-BendRate*Dt);
            Torso=FQuat::Slerp(Prior,Desired,Response);
            // The turning start already carries the shoulder through
            // toe-off. Only the running blend needs the old world
            // bearing. Integrate its steering through the rib damper.
            if(Supported&&RunningWeight>0.&&Pivot>0.&&Dt>0.&&!H.Falling&&H.Stumble<=0.) {
                const double YawStep=FMath::FindDeltaAngleDegrees(Facing.Yaw,OldFrame.Rotator().Yaw);
                const double CarryAngle=FMath::DegreesToRadians(YawStep)*ShoulderShare*RunningWeight*Response/(BendRate*Dt);
                Torso=FQuat(Up,CarryAngle)*Torso;
            }
        }
        H.TreadRoll=LandingRoll;
        if(LandingRoll!=0.) Torso=FQuat(V::ForwardVector,LandingRoll)*Torso;
        Pose[0]=FTransform(Torso,Joints[0]+Shift-Torso.RotateVector(Joints[0]));
        // Aim in the current body frame. The old head transform
        // already includes the chest rotation from the previous pose.
        const double DesiredLook=(Watching||H.Alarm>0.?Attention*FMath::Clamp(DangerAngle,-.94,.94):0.)+Passing.X;
        const double PriorLook=H.HasPose?FMath::DegreesToRadians(
            FMath::FindDeltaAngleDegrees(Facing.Yaw,Before[9].Rotator().Yaw)):DesiredLook;
        const double AimYaw=FMath::FInterpConstantTo(PriorLook,DesiredLook,Dt,4.54);
        const double ChestYaw=FMath::DegreesToRadians(Torso.Rotator().Yaw);
        const double NeckYaw=FMath::Clamp(FMath::UnwindRadians(AimYaw-ChestYaw),-.79,.79);
        const FQuat Look(Up,NeckYaw);
        const double GaitPitch=.10*H.Cower-.11*Run-Dash*FMath::Max(0.,Angles.Y-.23);
        const V GazeLine=Torso.RotateVector(Look.GetForwardVector());
        double NodBalance=-.084*Acceleration*Effort;
        if(StartDrive>0.&&Effort>0.) {
            // The start can have full upper-body drive at walking speed.
            // Match the skull's declination without changing horizontal
            // aim. Pitch turns the forward axis towards minus local up.
            const double Down=Gait.StartPitch(LaunchPhase,H.TurningStart,ToePhase);
            const double Vertical=Torso.GetUpVector().Z;
            const double Reach=FMath::Sqrt(GazeLine.Z*GazeLine.Z+Vertical*Vertical);
            if(Reach>1.e-6) {
                const double Target=FMath::Atan2(GazeLine.Z,Vertical)+
                    FMath::Asin(FMath::Clamp(FMath::Sin(Down)/Reach,-1.,1.));
                NodBalance=FMath::Lerp(NodBalance,Target-GaitPitch,StartDrive*Effort);
            }
        }
        const double NeckPitch=H.NeckTilt(GazeLine,GaitPitch,Attention,Watching,SeesHunter,Dt,NodBalance);
        // Keep the base of the neck over the collar. Only the short
        // segment above it carries forward flexion from the capture.
        const double Neck=Joints[9].Z-Joints[3].Z;
        const double Flexion=FMath::Clamp(Alignment.Z-Angles.Y*Dash,-.17,.18);
        const V NeckShift=(FQuat(V::RightVector,Flexion).RotateVector(Up)-Up)*Neck;
        Pose[9]=WalkingHead(Pose[0],Look,NeckPitch,NeckShift);
        if(Review&&Dist<330.&&Glance>.01)
            UE_LOG(LogTemp,Display,TEXT("Glance %.3f id %d range %.1f angle %.1f gaze %.1f shoulder %.1f rival %d"),
                Time,PedestrianId,Away.Size2D(),RelativeYaw,Pose[9].Rotator().Yaw,FMath::RadiansToDegrees(ShoulderLook),
                int(RivalPresent&&H.Danger.Equals(Rival.Pos(),1.)));
        if(Review&&Dist<330.) {
            const double Gap=PedestrianHeight*V::Dist(Pose[9].TransformPosition(Joints[9]),Pose[0].TransformPosition(Joints[9]));
            UE_LOG(LogTemp,Display,TEXT("Posture %.3f id %d collar %.2f twist %.1f pitch %.1f shield %.2f"),
                Time,PedestrianId,Gap,FMath::RadiansToDegrees(NeckYaw),FMath::RadiansToDegrees(NeckPitch),H.Cower);
        }
        const FQuat ShoulderLine=Torso*SocketTurn*FQuat(V::ForwardVector,Alignment.X);
        // The running arms are stored in travel space. Carry both links
        // through just the pitch added to this take, about its own rib
        // axis. The launch, cuff clearance and contact solve follow.
        const FQuat RunLean(RibRotation(Angles).RotateVector(V::RightVector),
            AlarmLean*Effort*(1.-StartDrive)*Urgency*Dash);
        // The start take stores arm vectors in the travel frame. Carry
        // both links through the extra tilt of the accelerating torso.
        // The take already supplies the turn and the elbow bend.
        FQuat ArmTilt=RunLean;
        if(StartDrive>0.) {
            const V From=RibRotation(Angles).RotateVector(Up);
            ArmTilt=FQuat::Slerp(FQuat::Identity,FQuat::FindBetweenNormals(From,Torso.RotateVector(Up)),StartDrive*Effort)*RunLean;
        }
        for(int b=0;b<2;b++) {
            const double Side=b?1.:-1.;
            const double FootTurn=FMath::FindDeltaAngleDegrees(Facing.Yaw,H.FootYaw[b]);
            V Pole(1.,Side*(.09+.13*H.Cower+.045*PivotStep)+Guide[b].Y+.42*H.Bank+Side*.26*FMath::Abs(H.Bank),0.);
            CrowdLeg(H,b,FrameOf,Targets[b]);
            H.FitLeg(b,Targets[b],Shift+HipShift[b],Pole.RotateAngleAxis(.54*FootTurn,Up));
        }
        // Reserve the ordinary skin slot before any delay. Keep only the
        // sampled tracks and inputs, never a pointer into the growing queue.
        int SkinSlot=INDEX_NONE;
        if(((P-Camera)|Lens.Vector())>=Dist*.42-160) {
            const int Interval=Dist>2850?3:Dist>1650?2:1;
            if((Frame+PedestrianId)%Interval==0) {
                SkinSlot=CrowdPoses.Num();
                QueueSkin();
            }
        }
        const V ArmTake[2][3]={{Sample(2),Sample(3),Sample(12)},{Sample(6),Sample(7),Sample(13)}};
        auto FinishArms=[=,this,&H,&Pose](const FTransform* PriorBones) {
        for(int b=0;b<2;b++) {
            const int J=1+b*4;
            const double Side=b?1.:-1.;
            // Retarget the wrist and the measured elbow side separately.
            // Straight-line aim alone lets a raised elbow switch sides.
            const V SocketLine=V::RightVector*Joints[J+2].Y;
            V Humerus=Pose[0].TransformPosition(Joints[J+2]-SocketLine)+ShoulderLine.RotateVector(SocketLine);
            const V Upper=Joints[J+3]-Joints[J+2],Lower=TipOf(J+3)-Joints[J+3];
            const double Guard=Side==Lead?H.Cower:H.Cower*H.Cower*(.54+.46*Reflex);
            const double Catch=FMath::Clamp(Side==H.StruckSide?.39*Buckle:Buckle+.76*Recoil,.0,1.);
            auto Direction=[&](int Track,V Out) {
                V Brace=Gait.At(FGait::Shield,RestPhase,Track);
                // One forearm protects the brow. The other crosses the
                // ribs a beat later. Retain the performer’s elbow sway.
                Brace.Y*=b?-1.:1.;
                const bool High=Side==Lead;
                const V Target=Track==2?V(High?.71:.36,Side*.45,High?-.42:-.83):
                    V(High?.11:.45,-Side*(High?.59:.84),High?.86:.22);
                Brace=FMath::Lerp(Brace,Target,.81).GetSafeNormal();
                const V Captured=ArmTake[b][Track-2];
                // The fitted run already includes the shoulder swing.
                const double ArmDrive=Side*Effort*FMath::Cos(H.Cycle+.08)*.118*(1.-Dash)*(1.-StartDrive);
                const V Swing=ArmTilt.RotateVector(FQuat(V::RightVector,-ArmDrive).RotateVector(Captured));
                return FMath::Lerp(FMath::Lerp(Swing,Brace,Guard),Out,Catch).GetSafeNormal(1.e-6,-Up);
            };
            V Lift=Direction(2,V(.42,Side*.56,-.63)),Reach=Direction(3,V(.87,Side*.23,.21));
            CrowdArm(H,b,FrameOf,Humerus,Lift,Reach);
            // Withdraw the near elbow and tuck the hand forward as
            // the shoulder rolls away. Preserve the opposite arm swing.
            const double Withdraw=FMath::Max(0.,Side*Duck);
            if(Withdraw>0.) {
                // Clear the elbow along the walk. A runner arriving
                // from behind needs the sleeve to come forward.
                // Carry the sleeve with the shoulder as it rolls
                // away. Leaving it vertical sends the palm into the thigh.
                const FQuat Carry(V::ForwardVector,YieldRoll);
                Lift=Carry.RotateVector(FQuat(V::RightVector,.41*Withdraw*Dir(SoundSide).X).RotateVector(Lift));
                Reach=Carry.RotateVector(FQuat(V::RightVector,-.76*Withdraw).RotateVector(Reach));
                // Preserve both bone lengths and elbow bend. Swing
                // the palm onto the tangent of the solved thigh using
                // the same radii as hand contact and the limb capsule.
                const V Hip=Pose[J].TransformPosition(Joints[J]);
                const V Knee=Pose[J+1].TransformPosition(Joints[J+1]);
                const V Span=Lift*Upper.Size()+Reach*Lower.Size();
                const V Palm=Humerus+Span;
                const V Gap=Palm-FMath::ClosestPointOnSegment(Palm,Hip,Knee);
                constexpr double Room=(7.+6.)/PedestrianHeight;
                if(Gap.SizeSquared()<Room*Room) {
                    const V Out=Gap.GetSafeNormal(1.e-10,V::RightVector*Side);
                    const double Raise=(Span|Out)+Room-Gap.Size();
                    const V Along=V::VectorPlaneProject(Span,Out).GetSafeNormal();
                    const V FreeSpan=Out*Raise+Along*FMath::Sqrt(FMath::Max(0.,Span.SizeSquared()-Raise*Raise));
                    const FQuat Adjust=FQuat::FindBetweenVectors(Span,FreeSpan);
                    Lift=Adjust.RotateVector(Lift);
                    Reach=Adjust.RotateVector(Reach);
                }
            }
            // The scanned jacket and sleeve occupy the same space
            // when the bare mannequin's elbow brushes the ribs.
            // Swing around the ribs, letting the hand fold back in.
            const double Free=Dash*(1.-FMath::Max(Guard,Catch));
            // A less forceful runner lets the forearm open on the
            // backward pass, then folds it to clear the hip.
            const V ElbowAxis=(Lift^Reach).GetSafeNormal();
            constexpr double SwingRoom=.17;
            double OpeningArc=SwingRoom*(1.-Carriage);
            if(Free>0.&&Lift.X<-.17&&Cadence!=1.&&H.Stumble<=0.&&!H.Falling&&Withdraw==0.) {
                // At the same speed a slower step gives the wrist a longer
                // swing. Scale the shoulder-to-wrist radius inversely with
                // cadence, within the existing range of free elbow bends.
                const double ElbowBend=FMath::Acos(Lift|Reach);
                const double ShapeRatio=(Upper.SizeSquared()+Lower.SizeSquared())/(2.*Upper.Size()*Lower.Size());
                const double GoalCos=(ShapeRatio+FMath::Cos(ElbowBend-OpeningArc))/FMath::Square(Cadence)-ShapeRatio;
                const double Arc=ElbowBend-FMath::Acos(FMath::Clamp(GoalCos,-1.,1.));
                OpeningArc=FMath::Lerp(OpeningArc,FMath::Clamp(Arc,0.,FMath::Min(ElbowBend,2.*SwingRoom)),1.-StartDrive);
            }
            const double Release=Free*OpeningArc*FMath::SmoothStep(.17,.79,-Lift.X);
            if(Release>0.&&!ElbowAxis.IsNearlyZero()) Reach=FQuat(ElbowAxis,-Release).RotateVector(Reach);
            const V FreePole=Lift;
            const double ForeAcross=Reach.Y;
            constexpr double RibWidth=.142;
            const double Backstroke=FMath::SmoothStep(.14,.79,-Lift.X);
            const double Clear=FMath::Lerp(RibWidth,.179,Backstroke);
            const double Outward=Free*FMath::Clamp((Clear-Side*Lift.Y*Upper.Size()-Side*(Humerus.Y-Shift.Y))/Upper.Size(),.0,.38);
            ClearSleeve(Lift,Reach,Side*Outward,Upper.Size(),Lower.Size());
            if(Side==H.StruckSide&&Shock>0.) {
                Lift=FMath::Lerp(Lift,V(-.84,Side*.4,-.37),FMath::Max(Shock*.82,Recoil*.87)).GetSafeNormal();
                Reach=FMath::Lerp(Reach,V(.51,Side*.49,.64),Shock*.73).GetSafeNormal();
            }
            if(H.Falling) {
                // Reach down before the torso takes the pavement. The
                // unblocked palm gets there first. Keep both elbows
                // bent so the forearms can absorb the landing.
                const bool FreeHand=Side!=H.StruckSide;
                const double ReachTime=.491-H.Stumble;
                const double Extend=FMath::SmoothStep(FreeHand?.0:.07,FreeHand?.188:.261,ReachTime);
                Lift=FMath::Lerp(Lift,V(.35,Side*.32,-.88),Extend).GetSafeNormal();
                Reach=FMath::Lerp(Reach,V(.91,Side*.12,-.39),Extend).GetSafeNormal();
            }
            V Wrist=Humerus+Lift*Upper.Size()+Reach*Lower.Size();
            TOptional<V> ContactTarget;
            if(H.HandFirst&&Side==H.StruckSide&&H.Stumble>0.) {
                // Keep the palm on the contact while the elbow folds.
                // Reach is still limited by the actual arm lengths.
                V Touch=H.HitPoint+H.Rebound*5.;
                bool SlidingArm=false;
                if(Crowd.IsValidIndex(H.HandContact.X)) {
                    const auto& Other=Crowd[H.HandContact.X];
                    if(!Other.Escaped&&H.HandContact.Y==INDEX_NONE)
                        H.HandContact.Y=NearestSurface(Other,LoadScan(Other.Id)[0],H.HitPoint);
                    if(!Other.Escaped&&Other.Deformed.IsValidIndex(H.HandContact.Y)) {
                        const FTransform& Garment=Other.Model->GetComponentTransform();
                        const V ClothPoint=Garment.TransformPosition(Other.Deformed[H.HandContact.Y]);
                        Touch=ClothPoint;
                        if(SinceHit>0.) {
                            // Cloth draws the palm along briefly. On a
                            // glancing blow the wrist slides instead of
                            // clinging to a departing point on the coat.
                            const V LastPalm=PriorBones[J+3].TransformPosition(TipOf(J+3));
                            const V Slide=FMath::Lerp(LastPalm,ClothPoint,.34-.20*Wet);
                            const int Patch=NearestSurface(Other,LoadScan(Other.Id)[0],Slide);
                            const V Near=Garment.TransformPosition(Other.Deformed[Patch]);
                            if(V::DistSquared(Near,Slide)<V::DistSquared(ClothPoint,Slide)) {
                                Touch=Near;
                                H.HandContact.Y=Patch;
                            }
                        }
                        Touch+=H.Rebound*3.;
                        SlidingArm=H.HasPose&&!H.Falling&&SinceHit>0.&&Dt>0.;
                    }
                }
                const V Palm=FrameOf.InverseTransformPosition(Touch);
                // Let the collarbone follow the reaching arm. The
                // elbow still has room to flex when the palm loads.
                const V PressArm=Palm-Humerus;
                const double Length=Upper.Size()+Lower.Size();
                const double Extend=FMath::Clamp(PressArm.Size()-.91*Length,.0,.032);
                Humerus+=PressArm.GetSafeNormal()*Extend*(1.-FMath::SmoothStep(.074,.183,SinceHit));
                const double ReachRatio=V::Dist(Humerus,Palm)/Length;
                const auto ContactFade=[](double Age){ return 1.-FMath::SmoothStep(.086,.202,Age); };
                const double Hold=ContactFade(SinceHit);
                const double GripWeight=1.-FMath::SmoothStep(.96,1.14,ReachRatio);
                const V FreeWrist=Wrist;
                Wrist=FMath::Lerp(FreeWrist,Palm,Hold*GripWeight);
                if(SlidingArm&&GripWeight<1.&&Hold>0.) {
                    // A departing sleeve loses purchase, not the arm's
                    // extension. Unload the previous chord by only this
                    // step's share of the same recovery curve.
                    const V PriorSpan=FrameOf.InverseTransformVector(PriorBones[J+3].TransformPosition(TipOf(J+3))-
                        PriorBones[J+2].TransformPosition(Joints[J+2]));
                    Wrist+=(Humerus+PriorSpan-FreeWrist)*((1.-GripWeight)*Hold/ContactFade(SinceHit-Dt));
                }
                if(Review&&SinceHit<.203&&H.HandContact.X!=INDEX_NONE) ContactTarget=Palm;
            }
            // Behind the turned ribs the travel-side plane can hold
            // the elbow out even when the sleeve clears the jacket.
            // Swivel about the fixed wrist chord toward the take. An
            // arc bounds displacement toward both the ribs and spine.
            double SleeveArc=0.;
            if(Outward>0.&&Backstroke>0.&&H.Stumble<=0.&&!H.Falling&&Withdraw==0.) {
                const V AtRibs=Pose[0].InverseTransformPosition(Humerus+Lift*Upper.Size())-Joints[0];
                const double ElbowRoom=FMath::Min(Side*AtRibs.Y-RibWidth,AtRibs.Size2D()-Clear);
                const double ForearmLoss=Side*(ForeAcross-Reach.Y)*Lower.Size();
                SleeveArc=FMath::Max(0.,FMath::Min(ForearmLoss,ElbowRoom))*Free*Backstroke*(1.-StartDrive);
            }
            FLegBend Arm(Humerus,Wrist,Upper,Lower,SleeveArc>0.?FreePole:Lift,
                SleeveArc>0.?Lift:V::ZeroVector,SleeveArc);
            if(H.HasPose&&H.Stumble>0.&&Dt>0.) {
                // Once the chest stops the wrist can no longer dictate
                // the elbow bend. Seat each joint on its own reach sphere
                // so the length clamp cannot pull it back through a face.
                const auto* Peer=H.HandFirst&&Side==H.StruckSide&&Crowd.IsValidIndex(H.HandContact.X)?
                    &Crowd[H.HandContact.X]:nullptr;
                auto SleeveTrace=[&](V From,V To,float Radius) {
                    return Trace(From,FrameOf.TransformPosition(To),Radius,H.Body,Peer?Peer->Body:nullptr);
                };
                auto SeatBone=[&](const FHitResult& Hit,V PivotPoint,V& EndPoint,double Extra=0.) {
                    if(!Hit.bBlockingHit) return false;
                    const V Axis=FrameOf.InverseTransformVectorNoScale(Hit.Normal);
                    const V Limit=FrameOf.InverseTransformPosition(Hit.Location+Hit.Normal*(Hit.PenetrationDepth+Extra));
                    if(((Limit-EndPoint)|Axis)<=0.) return false;
                    const V Span=EndPoint-PivotPoint;
                    const double Depth=FMath::Min(Span.Size(),(Limit-PivotPoint)|Axis);
                    V Slide=V::VectorPlaneProject(Span,Axis).GetSafeNormal();
                    if(Slide.IsNearlyZero()) {
                        V OtherAxis;
                        Axis.FindBestAxisVectors(Slide,OtherAxis);
                    }
                    EndPoint=PivotPoint+Axis*Depth+Slide*FMath::Sqrt(FMath::Max(.0,Span.SizeSquared()-Depth*Depth));
                    return true;
                };
                const auto ElbowHit=SleeveTrace(PriorBones[J+3].TransformPosition(Joints[J+3]),Arm.Knee,6.f);
                bool ElbowMoved=SeatBone(ElbowHit,Humerus,Arm.Knee);
                // The upper sleeve has the same six cm end caps as the
                // released bone. Both joints can clear a thin shelf.
                auto UpperContact=[&]() {
                    const V Inset=(Arm.Knee-Humerus).GetSafeNormal()*(6./PedestrianHeight);
                    return SleeveTrace(FrameOf.TransformPosition(Humerus+Inset),Arm.Knee-Inset,6.f);
                };
                auto LipHit=UpperContact();
                if(LipHit.bBlockingHit) {
                    // A cast down the arm can find the top of a lip
                    // entered from the side. Use the incoming face of
                    // that same obstacle first, then check the full span.
                    const V OldMid=PriorBones[J+2].TransformPosition((Joints[J+2]+Joints[J+3])*.5);
                    const auto InwardHit=SleeveTrace(OldMid,(Humerus+Arm.Knee)*.5,6.f);
                    if(!InwardHit.bStartPenetrating&&InwardHit.GetComponent()==LipHit.GetComponent()&&
                        SeatBone(InwardHit,Humerus,Arm.Knee)) {
                        ElbowMoved=true;
                        LipHit=UpperContact();
                    }
                    if(SeatBone(LipHit,Humerus,Arm.Knee)) ElbowMoved=true;
                }
                if(ElbowMoved)
                    Arm.Ankle=Arm.Knee+(Arm.Ankle-Arm.Knee).GetSafeNormal(1.e-6,Reach)*Lower.Size();
                SeatBone(SleeveTrace(PriorBones[J+3].TransformPosition(TipOf(J+3)),Arm.Ankle,7.f),Arm.Knee,Arm.Ankle);
                // Even two free joints can straddle the lower edge of a
                // rail. Sweep the shaft and leave room for the wider hand.
                SeatBone(SleeveTrace(FrameOf.TransformPosition(Arm.Knee),Arm.Ankle,6.f),Arm.Knee,Arm.Ankle,1.);
            }
            if(ContactTarget.IsSet()) {
                const double Span=Upper.Size()+Lower.Size();
                UE_LOG(LogTemp,Display,TEXT("Palm load %.3f id %d peer %d contact %.3f target %.2f reach %.2f gap %.2f"),
                    Time,PedestrianId,H.HandContact.X,SinceHit,V::Dist(Humerus,*ContactTarget)/Span,
                    V::Dist(Humerus,Arm.Ankle)/Span,V::Dist(Arm.Ankle,*ContactTarget)*PedestrianHeight);
            }
            // The local Y hinge of the forearm must be normal to the
            // solved bend. A shortest swing alone drops this roll on
            // both links. Ease it in as the elbow opens by a sleeve
            // radius. A straight or bracing arm keeps its free swing.
            const V ElbowPlane=(Arm.Ankle-Arm.Knee).GetSafeNormal()^(Arm.Knee-Humerus).GetSafeNormal();
            auto Place=[&](int Bone,V Base,V From,V To) {
                const V Axis=To.GetSafeNormal();
                FQuat Q=FQuat::FindBetweenNormals(From.GetSafeNormal(),Axis);
                const V Front=Q.GetForwardVector(),BendTo=Axis^ElbowPlane;
                const double Opening=Front|BendTo;
                if(Free>0.&&Opening>0.) {
                    const double Share=Free*FMath::SmoothStep(0.,6./PedestrianHeight,Opening*To.Size());
                    Q=FQuat(Axis,Share*FMath::Atan2((Front^BendTo)|Axis,Opening))*Q;
                }
                Pose[Bone]=FTransform(Q,Base-Q.RotateVector(Joints[Bone]));
            };
            Place(J+2,Humerus,Upper,Arm.Knee-Humerus);
            Place(J+3,Arm.Knee,Lower,Arm.Ankle-Arm.Knee);
            // Carry the captured wrist around the solved forearm.
            // When the palm braces, the contact solve owns the hand.
            const V Fore=RunLean.RotateVector(ArmTake[b][1]).GetSafeNormal(1.e-6,-Up);
            const V Palm=RunLean.RotateVector(ArmTake[b][2]).GetSafeNormal(1.e-6,Fore);
            const V Solved=(Arm.Ankle-Arm.Knee).GetSafeNormal(1.e-6,Fore);
            const V Hand=FQuat::FindBetweenNormals(Fore,Solved).RotateVector(Palm);
            const FQuat Bend=FQuat::FindBetweenNormals(Solved,Hand);
            const double Active=H.Falling?0.:1.-FMath::Max(Catch,Side==H.StruckSide&&H.HandFirst&&H.Stumble>0.?1.:0.);
            H.Palms[b]=FQuat::Slerp(FQuat::Identity,Bend,Active);
        }
        // Transfer centre and angular velocities into Chaos, including
        // the faster swing of a hand or foot relative to the pelvis.
        for(int i=0;i<10;i++) {
            FTransform Now=Pose[i]*FrameOf;
            V Center=(Joints[i]+TipOf(i))*.5;
            if(H.HasPose&&Dt>0) {
                H.JointSpeed[i]=((Now.TransformPosition(Center)-PriorBones[i].TransformPosition(Center))/Dt).GetClampedToMaxSize(1160);
                FQuat Turn=Now.GetRotation()*PriorBones[i].GetRotation().Inverse();
                if(Turn.W<0) Turn=Turn*-1.;
                H.Spin[i]=(Turn.ToRotationVector()/Dt).GetClampedToMaxSize(21.);
            } else {H.JointSpeed[i]=V::ZeroVector;H.Spin[i]=V::ZeroVector;}
        }
        if(Review&&Dist<330.&&Dt>0.) {
            const V A=FrameOf.TransformPosition(Pose[2].TransformPosition(TipOf(2)));
            const V B=FrameOf.TransformPosition(Pose[6].TransformPosition(TipOf(6)));
            const V Hip=FrameOf.TransformPosition(Pose[0].TransformPosition(Joints[0]));
            const V Side=FrameOf.GetUnitAxis(EAxis::Y);
            auto Extension=[&](int Leg) {
                const V HipJoint=Pose[Leg].TransformPosition(Joints[Leg]);
                const V Shoe=Pose[Leg+1].TransformPosition(TipOf(Leg+1));
                return V::Dist(HipJoint,Shoe)/(V::Dist(Joints[Leg],Joints[Leg+1])+V::Dist(Joints[Leg+1],TipOf(Leg+1)));
            };
            const V KneeL=FrameOf.TransformPosition(Pose[2].TransformPosition(Joints[2]));
            const V KneeR=FrameOf.TransformPosition(Pose[6].TransformPosition(Joints[6]));
            if(StartDrive>0.) {
                auto Relative=[&](V X){return (X.X-Joints[0].X-Shift.X)*PedestrianHeight;};
                // Measure the solved upper-arm sockets against the rib
                // frame with the same shrug, independent of world yaw.
                const V LaunchSockets=Pose[7].TransformPosition(Joints[7])-Pose[3].TransformPosition(Joints[3]);
                const V LaunchRibs=Pose[0].TransformVector(FQuat(V::ForwardVector,Alignment.X).RotateVector(V::RightVector));
                const double RibArc=FMath::Atan2((LaunchRibs^LaunchSockets).Z,Flat(LaunchRibs)|Flat(LaunchSockets));
                UE_LOG(LogTemp,Display,TEXT("Launch turn %.3f id %d phase %.3f turning %d weight %.4f take %.3f sockets %.3f"),
                    Time,PedestrianId,LaunchPhase,int(H.TurningStart),StartDrive,
                    FMath::RadiansToDegrees(Angles.Z-HipYaw),FMath::RadiansToDegrees(RibArc));
                UE_LOG(LogTemp,Display,TEXT("Departure %.3f id %d turn %d phase %.3f elbow %.2f %.2f wrist %.2f %.2f knee %.2f %.2f pelvis %.3f"),
                    Time,PedestrianId,int(H.TurningStart),LaunchPhase,
                    Relative(Pose[4].TransformPosition(Joints[4])),Relative(Pose[8].TransformPosition(Joints[8])),
                    Relative(Pose[4].TransformPosition(TipOf(4))),Relative(Pose[8].TransformPosition(TipOf(8))),
                    Relative(Pose[2].TransformPosition(Joints[2])),Relative(Pose[6].TransformPosition(Joints[6])),(Hip-P)|Side);
            }
            if(H.HipBank!=0.) for(int b=0;b<2;++b) if(H.Soles[b].Support.IsValid())
                UE_LOG(LogTemp,Display,TEXT("Hip bank %.3f id %d boot %d bank %.3f roll %.3f ankle %.5f cm"),
                    Time,PedestrianId,b,FMath::RadiansToDegrees(H.Bank),FMath::RadiansToDegrees(H.HipBank),
                    H.FootError(b,Targets[b])*PedestrianHeight);
            if(Pace>350.) {
                // Compare the solved arm arc with the recorded take in
                // the runner's frame, independent of street turns.
                const V Base=Pose[0].TransformPosition(Joints[0]);
                const V Socket=(Pose[7].TransformPosition(Joints[7])-Base)*PedestrianHeight;
                const V Across=Socket-(Pose[3].TransformPosition(Joints[3])-Base)*PedestrianHeight;
                const V Hips=Pose[5].TransformPosition(Joints[5])-Pose[1].TransformPosition(Joints[1]);
                // Compare like axes. A yaw extracted from the forward
                // vector also contains pitch when the runner banks.
                auto BearingOf=[](V Axis){return FMath::RadiansToDegrees(FMath::Atan2(-Axis.X,Axis.Y));};
                const V Elbow=(Pose[8].TransformPosition(Joints[8])-Base)*PedestrianHeight;
                const V Wrist=(Pose[8].TransformPosition(TipOf(8))-Base)*PedestrianHeight;
                UE_LOG(LogTemp,Display,TEXT("Arm path %.3f id %d phase %.3f hip %.2f chest %.2f take %.2f shoulder %.2f elbow %.2f hand %.2f %.2f ribs %.2f"),
                    Time,PedestrianId,TravelFraction,BearingOf(Hips),BearingOf(Across),
                    FMath::RadiansToDegrees(Angles.Z),Socket.X,Elbow.X,Wrist.X,Wrist.Z,
                    BearingOf(Pose[0].TransformVector(V::RightVector)));
            }
            UE_LOG(LogTemp,Display,TEXT("Traction %.3f id %d planted %d vx %.2f vy %.2f steer %.2f"),
                Time,PedestrianId,int(Supported),H.Heading.X*Speed,H.Heading.Y*Speed,
                FMath::FindDeltaAngleDegrees(Old.Rotation().Yaw,H.Heading.Rotation().Yaw));
            UE_LOG(LogTemp,Display,TEXT("Shoe path %.3f id %d speed %.1f phase %.3f feet %d%d hip %.1f %.1f %.1f lean %.1f left %.1f %.1f %.1f right %.1f %.1f %.1f width %.1f knees %.1f bearing %.1f turn %.1f reach %.3f %.3f roll %.2f %.2f"),
                Time,PedestrianId,Pace,TravelFraction,int(H.Soles[0].Support.IsValid()),int(H.Soles[1].Support.IsValid()),
                Hip.X,Hip.Y,Hip.Z,-Torso.Rotator().Pitch,A.X,A.Y,A.Z,B.X,B.Y,B.Z,(B-A)|Side,(KneeR-KneeL)|Side,Facing.Yaw,TurnAngle,
                Extension(1),Extension(5),H.FootPitch[0],H.FootPitch[1]);
        }
        if(Review&&H.Stumble>0.) {
            double Near=1.e6;
            for(const auto& Peer:Crowd) {
                if(&Peer==&H||Peer.Down||Peer.Escaped) continue;
                Near=FMath::Min(Near,V::Dist2D(P,Peer.Body->GetComponentLocation()));
            }
            const V ContactLine=Pose[7].TransformPosition(Joints[7])-Pose[3].TransformPosition(Joints[3]);
            const V MidShoulder=(Pose[7].TransformPosition(Joints[7])+Pose[3].TransformPosition(Joints[3]))*.5;
            const V Incline=FrameOf.TransformVector(MidShoulder-Pose[0].TransformPosition(Joints[0]));
            UE_LOG(LogTemp,Display,TEXT("Brace %.3f id %d side %.0f moment %.3f shock %.2f pelvis %.2f shoulder %.2f slide %.1f"),
                Time,PedestrianId,H.StruckSide,H.HitTurn,Shock,FMath::RadiansToDegrees(HipYaw),
                FMath::RadiansToDegrees(FMath::Atan2(-ContactLine.X,ContactLine.Y)),Incline|H.Rebound);
            UE_LOG(LogTemp,Display,TEXT("Recover %.3f id %d centre %.1f pace %.1f feet %d%d errors %.1f %.1f"),
                Time,PedestrianId,Near,Pace,int(H.Soles[0].Support.IsValid()),int(H.Soles[1].Support.IsValid()),
                H.FootError(0,Targets[0])*PedestrianHeight,H.FootError(1,Targets[1])*PedestrianHeight);
        }
        H.HasPose=true;
        if(SkinSlot!=INDEX_NONE)
            for(int i=0;i<10;i++) CrowdPoses[SkinSlot].Bones[i]=Pose[i];
        };
        // A later peer has yet to move. Fit once after its actual step,
        // before any ragdoll can consume the resulting joint velocities.
        if(H.HandFirst&&H.Stumble>0.&&H.HandContact.X>PedestrianId&&Crowd.IsValidIndex(H.HandContact.X))
            // Only a deferred fit needs to own the previous ten joints.
            Reaching.Emplace([FinishArms,Before]() { FinishArms(Before); });
        else FinishArms(Before);
    }
    for(auto& Finish:Reaching) Finish();
    // A walker just outside the active district can still receive a hit.
    for(const auto& Reply:Replies) if(!Reply.To->Escaped&&!Reply.To->Down) Reply.Apply();
}

void FStreet::FinishCrowd()
{
    for(const auto& Pending:CrowdPoses) {
        auto& H=Crowd[Pending.Index];
        const auto& Scan=LoadScan(H.Id)[0];
        Deform(H,Scan,Pending.Bones,Time,Tune.Gravity);
        if(Review&&!H.Down&&Pending.Index==FollowPedestrian()&&Time>0.) {
            // Check the actual sole against the street. An ankle can
            // stay above grade while the edge of its boot enters a step.
            const FTransform& ModelPose=H.Model->GetComponentTransform();
            double Low[2]={DBL_MAX,DBL_MAX},High[2]={-DBL_MAX,-DBL_MAX};
            double Gap[2]={DBL_MAX,DBL_MAX};
            for(int i=0;i<Scan.P.Num();++i) if(Scan.P[i].Z<.036) {
                const int b=Scan.P[i].Y>0.;
                const V X=ModelPose.TransformPosition(H.Deformed[i]);
                const V Top=V(X.X,X.Y,H.Body->GetComponentLocation().Z-48.);
                const auto Hit=Trace(Top,Top-Up*84,0,H.Body);
                if(Hit.bBlockingHit&&!Hit.bStartPenetrating&&Hit.ImpactNormal.Z>.7) {
                    const double Level=Hit.ImpactPoint.Z;
                    Low[b]=FMath::Min(Low[b],Level);
                    High[b]=FMath::Max(High[b],Level);
                    Gap[b]=FMath::Min(Gap[b],X.Z-Level);
                }
            }
            UE_LOG(LogTemp,Display,TEXT("Sole gap %.3f id %d left %.2f %.2f %.2f right %.2f %.2f %.2f"),
                Time,Pending.Index,Gap[0],Low[0],High[0],Gap[1],Low[1],High[1]);
            // Compare how the rendered fabric moves over each hip and
            // shoulder. Joint angles alone miss a rigid jacket.
            auto Across=[&](double Z,double Width) {
                V Sum[2]={V::ZeroVector,V::ZeroVector};
                int Count[2]={0,0};
                // Use the same authored landmarks irrespective of facet density.
                for(int i=0;i<Scan.PedestrianPoints;++i) {
                    const V X=Scan.P[i];
                    if(FMath::Abs(X.Z-Z)>.018||FMath::Abs(X.Y)>Width||FMath::Abs(X.Y)<.052) continue;
                    const int Side=X.Y>0.;
                    Sum[Side]+=H.Deformed[i];++Count[Side];
                }
                check(Count[0]&&Count[1]);
                const V Line=Sum[1]/Count[1]-Sum[0]/Count[0];
                return FMath::RadiansToDegrees(FMath::Atan2(-Line.X,Line.Y));
            };
            UE_LOG(LogTemp,Display,TEXT("Wrists %.3f id %d left %.2f right %.2f"),
                Time,Pending.Index,FMath::RadiansToDegrees(H.Palms[0].GetAngle()),FMath::RadiansToDegrees(H.Palms[1].GetAngle()));
            UE_LOG(LogTemp,Display,TEXT("Cloth %.3f id %d belt %.2f back %.2f sleeve %.2f"),
                Time,Pending.Index,Across(.542,.103),Across(.667,.098),Across(.76,.151));
        }
    }
    CrowdPoses.Reset();
}

// Keep the full street and crowd replay independent of this flat sprint.
// Only the alarm and clear route are supplied. People accelerates from rest
// and solves the floor, stance, boot pitch, pelvis and joints each tick.
bool FStreet::CheckSprint()
{
    constexpr float Dt=1.f/24.f;
    const V LaneStart=Player.Pos()+Up*33000.;
    auto* Deck=PrepareShape(TEXT("Cube"),TEXT("cement"),LaneStart+V(2100.,0.,-108.),V(5000,720,40),Rot::ZeroRotator);
    Solid(Deck,false);
    auto Lane=MakeUnique<FStreet>(Pawn);
    Lane->Player.Body=Player.Body;
    Lane->Won=true;
    auto& Runner=Lane->Crowd.AddDefaulted_GetRef();
    Runner.Id=Crowd[0].Id;
    Runner.Body=Component<UCapsuleComponent>();
    Runner.Body->SetCapsuleSize(28,88);
    Runner.Body->SetWorldLocation(LaneStart);
    Solid(Runner.Body,false);
    Runner.Last=LaneStart;
    Runner.Plants[0]=Runner.Plants[1]=LaneStart-Up*88.;
    Runner.Model=Model(Runner.Id,Runner.Plants[0],PedestrianHeight);
    Runner.Bind.Init(FTransform::Identity,10);
    Runner.Heading=Runner.Route=V::ForwardVector;
    Runner.Alarm=1.f;
    Runner.Decision=11.f;
    Runner.Danger=LaneStart-V::ForwardVector*600.;
    TArray<V> Boot[2];
    for(const V& X:LoadScan(Runner.Id)[0].P) if(X.Z<.036) {
        const int b=X.Y>0.;
        Boot[b].Add(X-TipOf(2+4*b));
    }
    struct FBeat {double Phase,Hip,Lean,Heel,Reach,Roll;bool Loaded;};
    TArray<FBeat> Beats[2];
    int CuffStance[2]{};
    double RearWrist[2]={-DBL_MAX,-DBL_MAX},RibMargin=DBL_MAX;
    double MidlineMiss=0.,ShrugMiss=0.;
    int LeanSupports=0;
    double CuffArcError=0.,CuffBendError=0.,CuffArcSpan=0.;
    double HingeMiss=0.,SleeveMiss=0.,JointSlip=0.,CapSlip=0.,CuffDrive=DBL_MAX;
    int SleeveSamples=0;
    int CoatSeams=0;
    double SidePull=0.,CoatWring=0.;
    bool OK=true;
    double SoleError=0.,AirSpeedChange=0.,HipJump=0.,PitchJump=0.;
    int AirFrames=0,Longest=0;
    for(int SampleId=1;SampleId<=240;++SampleId) {
        const bool Supported=Runner.Soles[0].Support.IsValid()||Runner.Soles[1].Support.IsValid();
        const V Before=Runner.WalkStep;
        // Use the ordinary offscreen solve. Geometry below uses the rigid
        // portion of each scanned sole without queuing a render update.
        Lane->Camera=Runner.Last+V::ForwardVector*3000.;
        Lane->Lens=Rot::ZeroRotator;
        Lane->Time=SampleId*Dt;
        Lane->Frame=SampleId;
        Lane->People(Dt);
        if(!Runner.HasPose||Runner.Down) {OK=false;break;}
        if(Runner.WalkStep.Size2D()/Dt<=390.) {
            if(!Beats[0].IsEmpty()) {OK=false;break;}
            continue;
        }
        if(!Supported) AirSpeedChange=FMath::Max(AirSpeedChange,V::Dist2D(Before,Runner.WalkStep)/Dt);
        const FTransform& ModelPose=Runner.Model->GetComponentTransform();
        const auto& Pose=Runner.Bind;
        const double Hip=ModelPose.TransformPosition(Pose[0].TransformPosition(Joints[0])).Z;
        const double Lean=-Pose[0].Rotator().Pitch;
        // The extra alarm lean tips the runner farther than the take.
        // Read both solved hands once cruising on one real support.
        // Sleeve clearance can move a wrist sideways. It preserves
        // elbow bend and the direction of the chord in the sagittal plane.
        if(Runner.Speed==421.f&&Runner.WalkStep.Size2D()/Dt>420.9&&
            (Runner.FirstStep==INDEX_NONE||Runner.Cycle/PI-Runner.FirstStep>=2.)) {
            static const FGait CuffRun;
            const double KeyPhase=FMath::Frac(Runner.Cycle/(2*PI));
            const double Weight=FMath::Lerp(FMath::SmoothStep(381.,608.,421.),1.,.72);
            auto FromRun=[&](int KeyIndex) {
                return FMath::Lerp(CuffRun.At(FGait::Run,KeyPhase,KeyIndex),CuffRun.At(FGait::Dash,KeyPhase,KeyIndex),Weight);
            };
            const V RibKey=FromRun(1);
            auto ChestAt=[&](double Extra) {
                return FQuat(Up,RibKey.Z)*FQuat(V::ForwardVector,RibKey.X)*FQuat(V::RightVector,RibKey.Y+Extra);
            };
            const FQuat AddedLean=ChestAt(.108)*ChestAt(0.).Inverse();
            // In the deep backswing the recorded forearm hangs outward.
            // Both hands must get outside the elbow during that pass,
            // with the dressed elbow still beside and behind the ribs.
            for(int SleeveSide=0;SleeveSide<2;++SleeveSide) {
                const int SleeveBone=3+4*SleeveSide;
                const double SignOut=SleeveSide?1.:-1.;
                if(AddedLean.RotateVector(FromRun(SleeveBone-1).GetSafeNormal()).X>-.79||
                    SignOut*AddedLean.RotateVector(FromRun(SleeveBone)).Y<=0.) continue;
                const V ElbowAt=Pose[SleeveBone+1].TransformPosition(Joints[SleeveBone+1]);
                const V HandAt=Pose[SleeveBone+1].TransformPosition(TipOf(SleeveBone+1));
                const V RibPoint=Pose[0].InverseTransformPosition(ElbowAt)-Joints[0];
                RibMargin=FMath::Min(RibMargin,FMath::Min(SignOut*RibPoint.Y-.142,RibPoint.Size2D()-.179)*PedestrianHeight);
                RearWrist[SleeveSide]=FMath::Max(RearWrist[SleeveSide],SignOut*(HandAt.Y-ElbowAt.Y)*PedestrianHeight);
            }
            for(int BootId=0;BootId<2;++BootId) if(Runner.Soles[BootId].Support.Get()==Deck) {
                ++CuffStance[BootId];
                // Once the start has settled, the leaning midline must
                // still follow the take. Splitting the twist between the
                // ribs and sockets cannot raise the advancing shoulder.
                if(FMath::Min(CuffStance[0],CuffStance[1])>=8) {
                    const V SocketL=Pose[3].TransformPosition(Joints[3]);
                    const V SocketR=Pose[7].TransformPosition(Joints[7]);
                    const V Centre=(SocketL+SocketR)*.5-Pose[0].TransformPosition(Joints[0]);
                    const V Captured=ChestAt(.108).RotateVector(Up)*(Joints[3].Z-Joints[0].Z);
                    const double Shrug=(Joints[7].Y-Joints[3].Y)*FMath::Sin(FromRun(11).X);
                    MidlineMiss=FMath::Max(MidlineMiss,V::Dist(Centre,Captured)*PedestrianHeight);
                    ShrugMiss=FMath::Max(ShrugMiss,FMath::Abs(((SocketR-SocketL)|Centre.GetSafeNormal())-Shrug)*PedestrianHeight);
                    LeanSupports|=1<<BootId;
                }
                for(int ArmId:{3,7}) {
                    const V SocketAt=Pose[ArmId].TransformPosition(Joints[ArmId]);
                    const V ElbowAt=Pose[ArmId+1].TransformPosition(Joints[ArmId+1]);
                    const V HandAt=Pose[ArmId+1].TransformPosition(TipOf(ArmId+1));
                    const V UpperLink=FromRun(ArmId-1).GetSafeNormal(),ForeLink=FromRun(ArmId).GetSafeNormal();
                    const V PlainSpan=UpperLink*V::Dist(Joints[ArmId],Joints[ArmId+1])+
                        ForeLink*V::Dist(Joints[ArmId+1],TipOf(ArmId+1));
                    const V Leaned=AddedLean.RotateVector(PlainSpan);
                    auto SideArc=[](V D){return V(D.X,0.,D.Z).GetSafeNormal();};
                    CuffArcSpan=FMath::Max(CuffArcSpan,V::Dist(Leaned,PlainSpan)*PedestrianHeight);
                    CuffArcError=FMath::Max(CuffArcError,V::Dist(SideArc(Leaned),SideArc(HandAt-SocketAt)));
                    const double SolvedBend=(ElbowAt-SocketAt).GetSafeNormal()|(HandAt-ElbowAt).GetSafeNormal();
                    CuffBendError=FMath::Max(CuffBendError,FMath::Abs(SolvedBend-(UpperLink|ForeLink)));
                    // The hand and elbow can trace the right arc while
                    // the jacket seam and the ragdoll hinge face sideways.
                    const V LowerAxis=(HandAt-ElbowAt).GetSafeNormal();
                    const V UpperAxis=(ElbowAt-SocketAt).GetSafeNormal();
                    const V FlexPlane=(LowerAxis^UpperAxis).GetSafeNormal();
                    HingeMiss=FMath::Max(HingeMiss,V::Dist(FlexPlane,Pose[ArmId+1].TransformVector(V::RightVector)));
                    SleeveMiss=FMath::Max(SleeveMiss,V::Dist(UpperAxis^FlexPlane,Pose[ArmId].TransformVector(V::ForwardVector)));
                    JointSlip=FMath::Max(JointSlip,V::Dist(ElbowAt,Pose[ArmId].TransformPosition(TipOf(ArmId)))*PedestrianHeight);
                    ++SleeveSamples;
                }
                if(CuffStance[BootId]==1) {
                    // Undo only the roll about each solved link. Compare
                    // both poses on the actual jacket, with no cloth history.
                    const auto& SleeveScan=LoadScan(Runner.Id)[0];
                    auto Untwisted=Pose;
                    for(int Segment:{3,4,7,8}) {
                        const V Start=Joints[Segment],Axis=(Segment%4==3?Joints[Segment+1]:TipOf(Segment))-Start;
                        const FQuat SwingOnly=FQuat::FindBetweenVectors(Axis,Pose[Segment].TransformVector(Axis));
                        Untwisted[Segment]=FTransform(SwingOnly,Pose[Segment].TransformPosition(Start)-SwingOnly.RotateVector(Start));
                    }
                    FPedestrian Dressed;
                    Dressed.Id=Runner.Id;
                    Dressed.Model=Runner.Model;
                    Deform(Dressed,SleeveScan,Untwisted.GetData(),Lane->Time,Lane->Tune.Gravity);
                    const auto Straight=MoveTemp(Dressed.Deformed);
                    Deform(Dressed,SleeveScan,Pose.GetData(),Lane->Time,Lane->Tune.Gravity);
                    int Caps=0,Cuffs[2]{};
                    V RunBand[2][2][2];
                    for(auto& FitBand:RunBand) for(auto& BandPair:FitBand) for(V& SideSum:BandPair) SideSum=V::ZeroVector;
                    int RunCount[2][2]{};
                    double Arc[2]{};
                    for(int i=0;i<Straight.Num();++i) {
                        const V X=SleeveScan.P[i];
                        const int SideId=X.Y>0.;
                        const double Travel=V::Dist(Straight[i],Dressed.Deformed[i])*PedestrianHeight;
                        // The live hem and back bands. Roll the elbow on the
                        // same pose without pulling the sewn torso around it.
                        const int BandId=X.Z>.6;
                        if(FMath::Abs(X.Z-(BandId?.667:.542))<=.018&&FMath::Abs(X.Y)>=.052&&
                           FMath::Abs(X.Y)<=(BandId?.098:.103)) {
                            ++RunCount[BandId][SideId];
                            RunBand[0][BandId][SideId]+=Straight[i];
                            RunBand[1][BandId][SideId]+=Dressed.Deformed[i];
                            const auto Links=SleeveScan.Bones[i],MassLink=SleeveScan.Weights[i];
                            if(!Links.R&&MassLink.R>127&&MassLink.G&&(Links.G==3||Links.G==7)) {
                                ++CoatSeams;
                                SidePull=FMath::Max(SidePull,Travel);
                            }
                        }
                        if(X.Z>=Joints[3].Z&&X.Z<.84&&FMath::Abs(X.Y)>.11) {
                            CapSlip=FMath::Max(CapSlip,Travel);
                            ++Caps;
                        }
                        if(X.Z>.52&&X.Z<.59&&SleeveScan.Bones[i].R==4+4*SideId&&SleeveScan.Weights[i].R==255) {
                            Arc[SideId]+=Travel;
                            ++Cuffs[SideId];
                        }
                    }
                    OK&=Caps>0&&Cuffs[0]>0&&Cuffs[1]>0;
                    for(const auto& BandCounts:RunCount) OK&=BandCounts[0]>0&&BandCounts[1]>0;
                    auto PanelYaw=[&](int FitId,int BandId) {
                        const V Across=RunBand[FitId][BandId][1]/FMath::Max(1,RunCount[BandId][1])-
                            RunBand[FitId][BandId][0]/FMath::Max(1,RunCount[BandId][0]);
                        return FMath::RadiansToDegrees(FMath::Atan2(-Across.X,Across.Y));
                    };
                    const double SewnTurn=PanelYaw(0,1)-PanelYaw(0,0);
                    const double DrivenTurn=PanelYaw(1,1)-PanelYaw(1,0);
                    CoatWring=FMath::Max(CoatWring,FMath::Abs(DrivenTurn-SewnTurn));
                    for(int SideId:{0,1}) CuffDrive=FMath::Min(CuffDrive,Arc[SideId]/FMath::Max(Cuffs[SideId],1));
                    // Express this stride in the chest frame. Past the
                    // cap blend the same material must follow the ribs
                    // even with a leaning chest and a swinging elbow.
                    const auto InLane=MoveTemp(Dressed.Deformed);
                    auto InChest=Pose;
                    const FTransform Level=Pose[0].Inverse();
                    for(auto& Link:InChest) Link=Link*Level;
                    Deform(Dressed,SleeveScan,InChest.GetData(),Lane->Time,Lane->Tune.Gravity);
                    double FrameSlip=0.;
                    int SewnCount[2]{};
                    for(int i=0;i<InLane.Num();++i) {
                        const V X=SleeveScan.P[i];
                        if(X.Z<Joints[3].Z||X.Z>=.84||FMath::Abs(X.Y)<=Joints[7].Y) continue;
                        const int SideId=X.Y>0.,Link=3+4*SideId;
                        const V Down=(Joints[Link+1]-Joints[Link]).GetSafeNormal();
                        if(((Joints[Link]-X)|Down)<.5*SleeveRadius) continue;
                        ++SewnCount[SideId];
                        FrameSlip=FMath::Max(FrameSlip,V::Dist(Level.TransformPosition(InLane[i]),Dressed.Deformed[i])*PedestrianHeight);
                    }
                    UE_LOG(LogTemp,Display,TEXT("Street cap frame foot %d samples %d %d slip %.5f cm"),
                        BootId,SewnCount[0],SewnCount[1],FrameSlip);
                    OK&=SewnCount[0]>0&&SewnCount[1]>0&&FrameSlip<.001;
                }
            }
        }
        if(!Beats[0].IsEmpty()) {
            HipJump=FMath::Max(HipJump,FMath::Abs(Hip-Beats[0].Last().Hip));
            PitchJump=FMath::Max(PitchJump,FMath::Abs(Lean-Beats[0].Last().Lean));
        }
        for(int b=0;b<2;++b) {
            const int J=1+4*b;
            const V ShoeJoint=TipOf(J+1);
            const V Heel=Pose[J+1].TransformPosition(ShoeJoint);
            const double Reach=V::Dist(Pose[J].TransformPosition(Joints[J]),Heel)/
                (V::Dist(Joints[J],Joints[J+1])+V::Dist(Joints[J+1],ShoeJoint));
            const double Roll=Runner.FootPitch[b];
            const bool Loaded=Runner.Soles[b].Support.IsValid();
            const double AnkleZ=ModelPose.TransformPosition(Heel).Z;
            const double Phase=FMath::Frac(Runner.Cycle/(2*PI)+.5*b);
            Beats[b].Add(FBeat{Phase,Hip,Lean,AnkleZ,Reach,Roll,Loaded});
            const FQuat Tilt(V::RightVector,Roll);
            double Gap=DBL_MAX;
            for(const V& X:Boot[b])
                Gap=FMath::Min(Gap,AnkleZ+PedestrianHeight*Tilt.RotateVector(X).Z-(LaneStart.Z-88.));
            OK&=Gap>=-1.&&Gap<110.;
            if(Loaded) {
                OK&=Runner.Soles[b].Support.Get()==Deck;
                SoleError=FMath::Max(SoleError,FMath::Abs(Gap));
            }
        }
        AirFrames=Beats[0].Last().Loaded||Beats[1].Last().Loaded?0:AirFrames+1;
        Longest=FMath::Max(Longest,AirFrames);
    }
    UE_LOG(LogTemp,Display,TEXT("Street sprint cuff feet %d %d span %.4f cm arc %.6f bend %.6f"),
        CuffStance[0],CuffStance[1],CuffArcSpan,CuffArcError,CuffBendError);
    OK&=CuffStance[0]>=8&&CuffStance[1]>=8&&CuffArcSpan>3.&&CuffArcError<.005&&CuffBendError<.005;
    UE_LOG(LogTemp,Display,TEXT("Street sprint rear wrist %.4f %.4f rib margin %.4f cm"),RearWrist[0],RearWrist[1],RibMargin);
    OK&=RearWrist[0]>0.&&RearWrist[1]>0.&&RibMargin>=-.001;
    UE_LOG(LogTemp,Display,TEXT("Street sprint lean supports %d midline %.5f cm shrug %.5f cm"),
        LeanSupports,MidlineMiss,ShrugMiss);
    OK&=LeanSupports==3&&MidlineMiss<.1&&ShrugMiss<.001;
    UE_LOG(LogTemp,Display,TEXT("Street sprint hinge %d lower %.6f upper %.6f joint %.6f cap %.6f cuff %.4f cm"),
        SleeveSamples,HingeMiss,SleeveMiss,JointSlip,CapSlip,CuffDrive);
    OK&=SleeveSamples>=32&&HingeMiss<.001&&SleeveMiss<.001&&JointSlip<.001&&CapSlip<.001&&CuffDrive>.1;
    UE_LOG(LogTemp,Display,TEXT("Sprint seams %d pull %.7f cm extra %.7f deg"),CoatSeams,SidePull,CoatWring);
    OK&=CoatSeams>0&&SidePull<.001&&CoatWring<.001;
    // The waistband and ribs set the diagonals across the lower jacket.
    // Isolate each end of the collarbone while keeping the hips still.
    for(double Side:{-1.,1.}) {
        const auto& Coat=LoadScan(Runner.Id)[0];
        FPedestrian ClothGauge;
        ClothGauge.Id=Runner.Id;
        ClothGauge.Model=Runner.Model;
        const FTransform TurnGauge(FQuat(Up,FMath::DegreesToRadians(Side*12.)));
        double Wrinkle[3]{};
        int Samples=0;
        for(int Mode=0;Mode<3;Mode++) {
            FTransform WaistPose[10];
            for(auto& JointPose:WaistPose) JointPose=FTransform::Identity;
            if(Mode!=0) WaistPose[0]=TurnGauge;
            if(Mode!=1) WaistPose[3]=WaistPose[7]=TurnGauge;
            Deform(ClothGauge,Coat,WaistPose,Lane->Time,Lane->Tune.Gravity);
            for(int i=0;i<Coat.P.Num();++i) {
                const V X=Coat.P[i];
                if(Coat.Bones[i].R!=0||Coat.Weights[i].R!=255||FMath::Abs(X.X)<=.07||X.Z<=.559||X.Z>=.655) continue;
                if(!Mode) ++Samples;
                const double LiftCm=PedestrianHeight*FMath::Abs(ClothGauge.Deformed[i].Size2D()-X.Size2D());
                Wrinkle[Mode]=FMath::Max(Wrinkle[Mode],LiftCm);
                OK&=ClothGauge.Normals[i].IsNormalized()&&
                    FMath::Abs(ClothGauge.Normals[i]|ClothGauge.ClothTangents[i].TangentX)<.001;
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Waist seam %.0f sockets %.5f ribs %.5f both %.5f cm samples %d"),
            Side,Wrinkle[0],Wrinkle[1],Wrinkle[2],Samples);
        OK&=Samples>0&&Wrinkle[0]<.001&&Wrinkle[1]>.1&&FMath::Abs(Wrinkle[1]-Wrinkle[2])<.001;
    }
    // Follow two directions in the actual scan through the opposed
    // shoulders and hips. A rotation of the rest normal misses the
    // vertical shear of the cloth as the runner leans into the sprint.
    {
        static const FGait ClothTake;
        const auto& Panel=LoadScan(Runner.Id)[0];
        FPedestrian ClothLight;
        ClothLight.Id=Runner.Id;
        ClothLight.Model=Runner.Model;
        const double PaceBlend=FMath::SmoothStep(381.,608.,421.);
        for(double KeyPhase:{0.,.375,.875}) {
            auto TrackAt=[&](int Key,double Mix) {
                return FMath::Lerp(ClothTake.At(FGait::Run,KeyPhase,Key),ClothTake.At(FGait::Dash,KeyPhase,Key),Mix);
            };
            const double BeltYaw=TrackAt(10,PaceBlend).X;
            const double PumpBlend=FMath::Lerp(PaceBlend,1.,.72);
            const V Tilt=TrackAt(1,PumpBlend);
            const FQuat RibSwing=FQuat(Up,FMath::Lerp(Tilt.Z,BeltYaw,.18))*
                FQuat(V::ForwardVector,Tilt.X)*FQuat(V::RightVector,Tilt.Y+.108);
            const FQuat HipSwing=FQuat(Up,BeltYaw)*FQuat(V::ForwardVector,TrackAt(11,PumpBlend).Y);
            FTransform PanelPose[10];
            for(int j=0;j<10;++j) {
                const bool LegJoint=j==1||j==2||j==5||j==6;
                const V PivotPoint=LegJoint?Up*.48:Joints[0];
                const FQuat Q=KeyPhase==0.?FQuat::Identity:(LegJoint?HipSwing:RibSwing);
                PanelPose[j]=FTransform(Q,PivotPoint-Q.RotateVector(PivotPoint));
            }
            ClothLight.Damaged.Reset();
            Deform(ClothLight,Panel,PanelPose,Lane->Time,Lane->Tune.Gravity);
            const auto Base=ClothLight.Deformed;
            const auto LightN=ClothLight.Normals;
            const auto LightU=ClothLight.ClothTangents;
            int Woven=0;
            double WorstN=0.,WorstU=0.;
            for(bool Crosswise:{false,true}) {
                ClothLight.Damaged=Panel.P;
                for(int i=0;i<Panel.P.Num();++i) {
                    const V U=Panel.Tangents[i].TangentX;
                    ClothLight.Damaged[i]+=(Crosswise?(Panel.N[i]^U):U)*1.e-6;
                }
                Deform(ClothLight,Panel,PanelPose,Lane->Time,Lane->Tune.Gravity);
                for(int i=0;i<Panel.P.Num();++i) {
                    const V X=Panel.P[i];
                    if(Panel.Bones[i].R!=0||Panel.Weights[i].R!=255||X.Z<=.515||X.Z>=.738||X.Size2D()<.03) continue;
                    const V Walk=(ClothLight.Deformed[i]-Base[i]).GetSafeNormal(1.e-18);
                    WorstN=FMath::Max(WorstN,FMath::Abs(LightN[i]|Walk));
                    if(!Crosswise) WorstU=FMath::Max(WorstU,V::Dist(Walk,LightU[i].TangentX));
                    OK&=Walk.IsNormalized()&&LightN[i].IsNormalized()&&
                        LightU[i].bFlipTangentY==Panel.Tangents[i].bFlipTangentY;
                    ++Woven;
                }
            }
            UE_LOG(LogTemp,Display,TEXT("Street cloth axes %.3f walks %d normal %.6f tangent %.6f"),KeyPhase,Woven,WorstN,WorstU);
            OK&=Woven>100&&WorstN<.002&&WorstU<.002;
        }
    }
    // Sample the jacket itself at the two intermediate spine joints of
    // the running takes. Each joint contributes about a third of the
    // hip-to-rib turn. Leave out vertices also driven by an arm or leg.
    for(double Side:{-1.,1.}) {
        const auto& Coat=LoadScan(Runner.Id)[0];
        const double HipTurn=Side*FMath::DegreesToRadians(12.5);
        const double RibTurn=-Side*FMath::DegreesToRadians(10.);
        FTransform Crossed[10];
        for(int j=0;j<10;j++)
            Crossed[j]=FTransform(FQuat(Up,j==1||j==2||j==5||j==6?HipTurn:RibTurn));
        Deform(Runner,Coat,Crossed,Lane->Time,Lane->Tune.Gravity);
        double Share[2]{};
        int Count[2]{};
        for(int i=0;i<Coat.P.Num();++i) {
            const V X=Coat.P[i];
            if(Coat.Bones[i].R!=0||Coat.Weights[i].R!=255||FMath::Abs(X.Y)<.052||FMath::Abs(X.Y)>.098) continue;
            const int Band=X.Z>.64;
            if(FMath::Abs(X.Z-(Band?.675:.603))>.016) continue;
            const V From=Flat(X),To=Flat(Runner.Deformed[i]);
            const double Turn=FMath::Atan2((From^To).Z,From|To);
            Share[Band]+=(Turn-HipTurn)/(RibTurn-HipTurn);
            ++Count[Band];
            OK&=Runner.Normals[i].IsNormalized()&&
                FMath::Abs(Runner.Normals[i]|Runner.ClothTangents[i].TangentX)<.001;
        }
        for(int j=0;j<2;j++) Share[j]/=FMath::Max(1,Count[j]);
        UE_LOG(LogTemp,Display,TEXT("Street spine %.0f lumbar %.4f ribs %.4f samples %d %d"),
            Side,Share[0],Share[1],Count[0],Count[1]);
        OK&=Count[0]>0&&Count[1]>0&&FMath::Abs(Share[0]-1./3.)<.06&&FMath::Abs(Share[1]-2./3.)<.06;
        // Compare the rendered triangle interior with the same garment
        // evaluated at its rest centroid. Probe only the unseamed panel
        // bound entirely to the ribs, away from either arm or waistband.
        {
            FPedestrian FoldGauge;
            FoldGauge.Id=Runner.Id;
            FoldGauge.Model=Runner.Model;
            FoldGauge.Damaged=Coat.P;
            auto RibPoint=[&](int i) {return Coat.Bones[i].R==0&&Coat.Weights[i].R==255;};
            auto BackPoint=[&](int i) {
                const V X=Coat.P[i];
                return RibPoint(i)&&X.X<-.075&&FMath::Abs(X.Y)<.11&&X.Z>.531&&X.Z<.747;
            };
            struct FBackSample {int Probe;V Draw;double Area;};
            TArray<FBackSample> BackSamples;
            int RibSlot=0;
            for(int j=0;j<Coat.Index.Num();j+=3) {
                const int A=Coat.Index[j],B=Coat.Index[j+1],C=Coat.Index[j+2];
                if(!BackPoint(A)||!BackPoint(B)||!BackPoint(C)) continue;
                while(RibSlot<Coat.P.Num()&&!RibPoint(RibSlot)) ++RibSlot;
                if(RibSlot==Coat.P.Num()) {OK=false;break;}
                const double Projected=.5*FMath::Abs(((Coat.P[B]-Coat.P[A])^(Coat.P[C]-Coat.P[A])).X);
                FoldGauge.Damaged[RibSlot]=(Coat.P[A]+Coat.P[B]+Coat.P[C])/3.;
                const V Draw=(Runner.Deformed[A]+Runner.Deformed[B]+Runner.Deformed[C])/3.;
                BackSamples.Add({RibSlot++,Draw,Projected});
            }
            Deform(FoldGauge,Coat,Crossed,Lane->Time,Lane->Tune.Gravity);
            double BackArea=0.,ErrorArea=0.,WorstFold=0.;
            for(const auto& Sample:BackSamples) {
                const double Miss=V::Dist(Sample.Draw,FoldGauge.Deformed[Sample.Probe])*PedestrianHeight;
                ErrorArea+=Sample.Area*Miss*Miss;
                BackArea+=Sample.Area;
                WorstFold=FMath::Max(WorstFold,Miss);
            }
            const double RmsFold=FMath::Sqrt(ErrorArea/FMath::Max(BackArea,1.e-12));
            BackArea*=PedestrianHeight*PedestrianHeight;
            UE_LOG(LogTemp,Display,TEXT("Street fold sampling %.0f faces %d area %.2f rms %.4f worst %.4f cm"),
                Side,BackSamples.Num(),BackArea,RmsFold,WorstFold);
            OK&=BackArea>800.&&RmsFold<.25&&WorstFold<.5;
        }
        // Strip the folds from each jacket edge, keeping the resolved
        // angle. Cloth takes up slack along the shorter diagonal.
        for(int Panel:{-1,1}) {
            auto PanelPoint=[&](int i) {
                const V X=Coat.P[i];
                return Panel*X.X>.07&&X.Z>.559&&X.Z<.655&&Coat.Bones[i].R==0&&Coat.Weights[i].R==255;
            };
            auto Plain=[&](int i) {
                return Flat(Runner.Deformed[i]).GetSafeNormal()*Coat.P[i].Size2D()+Up*Coat.P[i].Z;
            };
            double Slope2[2]{},Across2=0.;
            int Diagonals[2]{};
            for(int i=0;i<Coat.Index.Num();i+=3) for(int j=0;j<3;++j) {
                const int A=Coat.Index[i+j],B=Coat.Index[i+(j+1)%3];
                if(!PanelPoint(A)||!PanelPoint(B)) continue;
                const V Span=Coat.P[A]-Coat.P[B];
                const double Length2=Span.SizeSquared();
                if(Length2<1.e-7||FMath::Abs(Span.Y*Span.Z)<.32*Length2) continue;
                const int Shortened=V::DistSquared(Plain(A),Plain(B))<Length2;
                const double Relief=Runner.Deformed[A].Size2D()-Runner.Deformed[B].Size2D()-
                    (Coat.P[A].Size2D()-Coat.P[B].Size2D());
                Slope2[Shortened]+=Relief*Relief/Length2;
                ++Diagonals[Shortened];
                // Vertical-only shading leaves the horizontal normal at
                // the same angle to the panel as in the untwisted scan.
                const V RestN=Flat(Coat.N[A]).GetSafeNormal();
                const V LiveN=Flat(Runner.Normals[A]).GetSafeNormal();
                Across2+=FMath::Square((LiveN|Plain(A))-(RestN|Coat.P[A]));
            }
            for(int j=0;j<2;++j) Slope2[j]/=FMath::Max(1,Diagonals[j]);
            UE_LOG(LogTemp,Display,TEXT("Street bias %.0f panel %d compressed %.5f/%d taut %.5f/%d shade %.8f"),
                Side,Panel,Slope2[1],Diagonals[1],Slope2[0],Diagonals[0],Across2);
            OK&=Diagonals[0]>0&&Diagonals[1]>0&&Slope2[1]>Slope2[0]&&Across2>1.e-7;
        }
        // Repeat that weight transfer from a neutral hip. Measure the
        // loose cloth against the same solved pose with no movement.
        const TArray<V> Instant=Runner.Deformed;
        FTransform Neutral[10];
        for(auto& Joint:Neutral) Joint=FTransform::Identity;
        Deform(Runner,Coat,Neutral,Lane->Time,Lane->Tune.Gravity);
        Deform(Runner,Coat,Crossed,Lane->Time+Dt,Lane->Tune.Gravity);
        double Lag=0.,Lift=0.,Drift=0.,Settled=0.;
        int Strip=0,Folds=0;
        for(int i=0;i<Coat.P.Num();++i) {
            const V X=Coat.P[i],Shift=(Runner.Deformed[i]-Instant[i])*PedestrianHeight;
            if(X.X<-.102&&X.Z>.463&&X.Z<.48&&FMath::Abs(X.Y)>.028&&FMath::Abs(X.Y)<.091) {
                Lag+=Side*Shift.Y;
                Lift+=Shift.Z;
                ++Strip;
                OK&=Runner.Normals[i].IsNormalized()&&
                    FMath::Abs(Runner.Normals[i]|Runner.ClothTangents[i].TangentX)<.001;
            }
            if(X.Z>.531||X.Z<.45||X.X>-.09) Drift=FMath::Max(Drift,Shift.Size());
        }
        for(int i=0;i<Coat.Index.Num();i+=3) {
            const int A=Coat.Index[i],B=Coat.Index[i+1],C=Coat.Index[i+2];
            const V X=Coat.P[A];
            if(X.X>-.075||X.Z<.44||X.Z>.55) continue;
            auto Face=[&](const TArray<V>& Mesh) { return (Mesh[B]-Mesh[A])^(Mesh[C]-Mesh[A]); };
            Folds+=(Face(Instant)|Face(Runner.Deformed))<0.;
        }
        Deform(Runner,Coat,Crossed,Lane->Time+2.*Dt,Lane->Tune.Gravity);
        for(int i=0;i<Coat.P.Num();++i) {
            const V X=Coat.P[i];
            if(X.X<-.102&&X.Z>.463&&X.Z<.48&&FMath::Abs(X.Y)>.028&&FMath::Abs(X.Y)<.091)
                Settled+=Side*(Runner.Deformed[i].Y-Instant[i].Y)*PedestrianHeight;
        }
        UE_LOG(LogTemp,Display,TEXT("Street hem %.0f samples %d lag %.3f lift %.3f return %.3f fixed %.5f folds %d"),
            Side,Strip,Lag/FMath::Max(1,Strip),Lift/FMath::Max(1,Strip),Settled/FMath::Max(1,Strip),Drift,Folds);
        OK&=Strip>=6&&Lag>1.5*Strip&&Lift>.15*Strip&&Settled>0.&&Settled<.85*Lag&&Drift<.001&&!Folds;
        // A long gap in skin updates must discard the previous motion.
        Deform(Runner,Coat,Crossed,Lane->Time+1.,Lane->Tune.Gravity);
        for(int i=0;i<Instant.Num();++i) OK&=Instant[i].Equals(Runner.Deformed[i],.000001);
    }
    // A lateral cut changes the coat's street velocity even with a
    // fixed local hip pose. Cruise first, take load through four film
    // frames, then resume after a gap with no impulse from the old cut.
    for(double CutSide:{-1.,1.}) {
        double PriorTrail=0.;
        for(int ClothHz:{24,48}) {
            FPedestrian MovingHem;
            MovingHem.Id=Runner.Id;
            MovingHem.Model=Runner.Model;
            MovingHem.Speed=421.f;
            const auto& PivotScan=LoadScan(Runner.Id)[0];
            const V StartCoat=Runner.Model->GetComponentLocation();
            const FQuat CoatAxes=Runner.Model->GetComponentQuat();
            FTransform TackPose[10];
            for(auto& Joint:TackPose) Joint=FTransform::Identity;
            auto MoveCoat=[&](double T,double SideCm) {
                Runner.Model->SetWorldLocation(StartCoat+CoatAxes.RotateVector(V(390.*T,CutSide*SideCm,0.)));
                Deform(MovingHem,PivotScan,TackPose,Lane->Time+T,Lane->Tune.Gravity);
            };
            for(int CutStep=-2;CutStep<0;++CutStep) {
                const double T=double(CutStep)/ClothHz;
                MoveCoat(T,60.*T);
            }
            double FixedSeam=0.,FreeEdge=0.;
            int HemPoints=0;
            for(int ReadTurn=0;ReadTurn<4;++ReadTurn) {
                if(!ReadTurn) MoveCoat(0.,0.);
                else if(ReadTurn==1) for(int CutStep=1;CutStep<=ClothHz/6;++CutStep) {
                    const double T=double(CutStep)/ClothHz;
                    MoveCoat(T,60.*T+600.*T*T);
                } else MoveCoat(1.+double(ReadTurn-2)/ClothHz,0.);
                for(int i=0;i<PivotScan.P.Num();++i) {
                    const V X=PivotScan.P[i];
                    if(X.X>-.102||FMath::Abs(X.Y)<=.028||FMath::Abs(X.Y)>=.091) continue;
                    const V Pull=(MovingHem.Deformed[i]-X)*PedestrianHeight;
                    if(X.Z>.531&&X.Z<.57) FixedSeam=FMath::Max(FixedSeam,Pull.Size());
                    if(X.Z<=.463||X.Z>=.48) continue;
                    if(ReadTurn!=1) FixedSeam=FMath::Max(FixedSeam,Pull.Size());
                    else {FreeEdge-=CutSide*Pull.Y;++HemPoints;}
                }
            }
            Runner.Model->SetWorldLocation(StartCoat);
            FreeEdge/=FMath::Max(1,HemPoints);
            UE_LOG(LogTemp,Display,TEXT("Street cloth cut %.0f %d Hz hem %.4f cm points %d seam and coast %.6f cm"),
                CutSide,ClothHz,FreeEdge,HemPoints,FixedSeam);
            OK&=HemPoints>=6&&FreeEdge>1.&&FreeEdge<4.&&FixedSeam<.001&&
                (ClothHz==24||FMath::Abs(FreeEdge-PriorTrail)<.1);
            PriorTrail=FreeEdge;
        }
    }
    // Keep the pose and heading fixed to isolate street acceleration.
    // Read the published jacket after cruising, driving 310 -> 410 cm/s,
    // coasting at 410, then braking at the same rate as the launch.
    double LastTakeoff=0.;
    for(int CoatHz:{24,60}) {
        FPedestrian FreeCoat;
        FreeCoat.Id=Runner.Id;
        FreeCoat.Model=Runner.Model;
        FreeCoat.FootYaw[0]=FreeCoat.FootYaw[1]=Runner.Model->GetComponentRotation().Yaw;
        const auto& ScanCoat=LoadScan(Runner.Id)[0];
        const V CoatStart=Runner.Model->GetComponentLocation();
        const V AlongCoat=Runner.Model->GetForwardVector();
        FTransform CoatPose[10];
        for(auto& Joint:CoatPose) Joint=FTransform::Identity;
        double AnchorDrift=0.,Inward=0.;
        int Folds=0,HemPoints=0;
        V Measured[4]={V::ZeroVector,V::ZeroVector,V::ZeroVector,V::ZeroVector};
        for(int CoatTick=-2;CoatTick<=CoatHz/3;++CoatTick) {
            const double T=double(CoatTick)/CoatHz;
            const double Push=FMath::Max(.0,T),Coast=FMath::Max(.0,T-1./6.),Brake=FMath::Max(.0,T-.25);
            FreeCoat.Speed=float(310.+600.*(Push-Coast-Brake));
            Runner.Model->SetWorldLocation(CoatStart+AlongCoat*(310.*T+300.*(Push*Push-Coast*Coast-Brake*Brake)));
            Deform(FreeCoat,ScanCoat,CoatPose,Lane->Time+T,Lane->Tune.Gravity);
            if(CoatTick<0) continue;
            const auto& MeshCoat=FreeCoat.Model->GetProcMeshSection(0)->ProcVertexBuffer;
            if(MeshCoat.Num()!=ScanCoat.P.Num()) {OK=false;break;}
            V Pull=V::ZeroVector;
            HemPoints=0;
            for(int i=0;i<ScanCoat.P.Num();++i) {
                const V X=ScanCoat.P[i],Shift=(MeshCoat[i].Position-X)*PedestrianHeight;
                if(X.Z<.036||(X.Z>.531&&X.Z<.57&&X.X<-.09)) AnchorDrift=FMath::Max(AnchorDrift,Shift.Size());
                if(X.X>=-.102||X.Z<=.463||X.Z>=.48||FMath::Abs(X.Y)<=.028||FMath::Abs(X.Y)>=.091) continue;
                Pull+=Shift;
                ++HemPoints;
                Inward=FMath::Max(Inward,Shift.X);
                OK&=MeshCoat[i].Normal.IsNormalized()&&FMath::Abs(MeshCoat[i].Normal|MeshCoat[i].Tangent.TangentX)<.001;
            }
            const int PhaseIndex=CoatTick==0?0:CoatTick==CoatHz/6?1:CoatTick==CoatHz/4?2:CoatTick==CoatHz/3?3:-1;
            if(PhaseIndex>=0) Measured[PhaseIndex]=Pull/FMath::Max(1,HemPoints);
            for(int i=0;i<ScanCoat.Index.Num();i+=3) {
                const int A=ScanCoat.Index[i],B=ScanCoat.Index[i+1],C=ScanCoat.Index[i+2];
                const V X=ScanCoat.P[A];
                if(X.X>-.075||X.Z<.44||X.Z>.55) continue;
                const V Rest=(ScanCoat.P[B]-X)^(ScanCoat.P[C]-X);
                const V Bent=(MeshCoat[B].Position-MeshCoat[A].Position)^(MeshCoat[C].Position-MeshCoat[A].Position);
                Folds+=(Rest|Bent)<0.;
            }
        }
        Runner.Model->SetWorldLocation(CoatStart);
        const double Takeoff=-Measured[1].X;
        UE_LOG(LogTemp,Display,TEXT("Street coat drive %d Hz points %d start %.4f rear %.4f rise %.4f coast %.4f brake %.4f inward %.5f seam %.5f folds %d"),
            CoatHz,HemPoints,Measured[0].Size(),Takeoff,Measured[1].Z,-Measured[2].X,Measured[3].Size(),Inward,AnchorDrift,Folds);
        OK&=HemPoints>=6&&Measured[0].IsNearlyZero(.001)&&Takeoff>1.&&Takeoff<4.&&Measured[1].Z>.2&&
            -Measured[2].X>.5&&-Measured[2].X<Takeoff&&Measured[3].Size()<.1&&Inward<.001&&AnchorDrift<.001&&!Folds&&
            (CoatHz==24||FMath::Abs(Takeoff-LastTakeoff)<.2);
        LastTakeoff=Takeoff;
    }
    // Keep the pose fixed through a planted cut. The street velocity
    // changes for 1/12 s and then stays constant. Only the garment
    // can lag behind the spine once the push is over.
    for(double CutHand:{-1.,1.}) {
        double PriorPanel=0.;
        for(int BackHz:{24,60}) {
            const auto& BackScan=LoadScan(Runner.Id)[0];
            const auto BackOrigin=Runner.Model->GetComponentTransform();
            FPedestrian BackRunner;
            BackRunner.Id=Runner.Id;
            BackRunner.Model=Runner.Model;
            BackRunner.Speed=421.f;
            FTransform BackBind[10];
            for(auto& Joint:BackBind) Joint=FTransform::Identity;
            auto RearPanel=[&](double T) {
                const double Push=FMath::Square(FMath::Max(0.,T))-FMath::Square(FMath::Max(0.,T-1./12.));
                Runner.Model->SetWorldLocation(BackOrigin.TransformPositionNoScale(V(410.*T,360.*CutHand*Push,0.)));
                Deform(BackRunner,BackScan,BackBind,Lane->Time+T,Lane->Tune.Gravity);
            };
            double Plane[4]{},Stitches=0.;
            int Points=0,Inverted=0;
            for(int TickBack=-2;TickBack<=BackHz/6+1;++TickBack) {
                const bool StaleBack=TickBack>BackHz/6;
                RearPanel(StaleBack?1.:double(TickBack)/BackHz);
                if(!StaleBack&&(TickBack<0||TickBack%(BackHz/12))) continue;
                const auto& DrawBack=Runner.Model->GetProcMeshSection(0)->ProcVertexBuffer;
                if(DrawBack.Num()!=BackScan.P.Num()) {OK=false;break;}
                double SlipBack=0.;
                Points=0;
                for(int i=0;i<BackScan.P.Num();++i) {
                    const V X=BackScan.P[i],Shift=(DrawBack[i].Position-X)*PedestrianHeight;
                    if(X.Z>.531&&X.Z<.80&&(X.Z<.57||X.Z>.747||X.X>=0.||FMath::Abs(X.Y)>.11))
                        Stitches=FMath::Max(Stitches,Shift.Size());
                    if(X.X>=-.092||FMath::Abs(X.Y)>=.066||X.Z<=.61||X.Z>=.70) continue;
                    SlipBack-=CutHand*Shift.Y;
                    ++Points;
                    OK&=DrawBack[i].Normal.IsNormalized()&&FMath::Abs(DrawBack[i].Normal|DrawBack[i].Tangent.TangentX)<.001;
                }
                Plane[StaleBack?3:TickBack/(BackHz/12)]=SlipBack/FMath::Max(1,Points);
                for(int k=0;k<BackScan.Index.Num();k+=3) {
                    const int A=BackScan.Index[k],B=BackScan.Index[k+1],C=BackScan.Index[k+2];
                    const V X=BackScan.P[A];
                    if(X.Z<.54||X.Z>.78||X.X>=0.) continue;
                    const V Base=(BackScan.P[B]-X)^(BackScan.P[C]-X);
                    const V Live=(DrawBack[B].Position-DrawBack[A].Position)^(DrawBack[C].Position-DrawBack[A].Position);
                    Inverted+=(Base|Live)<0.;
                }
            }
            Runner.Model->SetWorldLocation(BackOrigin.GetLocation());
            UE_LOG(LogTemp,Display,TEXT("Street back carry %.0f %d Hz n %d coast %.4f cut %.4f release %.4f stale %.4f fixed %.5f folds %d"),
                CutHand,BackHz,Points,Plane[0],Plane[1],Plane[2],Plane[3],Stitches,Inverted);
            OK&=Points>=8&&FMath::Abs(Plane[0])<.001&&Plane[1]>.5&&Plane[2]>Plane[1]&&Plane[2]<3.&&
                FMath::Abs(Plane[3])<.001&&Stitches<.001&&!Inverted&&(BackHz==24||FMath::Abs(Plane[2]-PriorPanel)<.1);
            PriorPanel=Plane[2];
        }
    }
    // Carry the 1.5% body-length drive over the rolling shoe first
    // inside the skeleton and then in its street transform. The same
    // belt path must give the same visible hem through takeoff and recovery.
    for(int TackHz:{24,60,120}) {
        FPedestrian LocalTail,StreetTail;
        for(auto* SampleTail:{&LocalTail,&StreetTail}) {
            SampleTail->Id=Runner.Id;
            SampleTail->Model=Runner.Model;
            SampleTail->Speed=421.f;
        }
        const auto& TackScan=LoadScan(Runner.Id)[0];
        const auto TackBase=Runner.Model->GetComponentTransform();
        int FreeTacks=0;
        double OriginMiss=0.,ToeLagCm=0.,BeltMiss=0.;
        for(int TackStep=0;TackStep<=TackHz/3;TackStep++) {
            const double T=double(TackStep)/TackHz;
            const double Toe=FMath::Frac(2.*1.57*T);
            const V Takeoff=V::ForwardVector*(.015*FMath::SmoothStep(.23,.44,Toe)*(1.-FMath::SmoothStep(.54,.79,Toe)));
            auto AdvanceCoat=[&](FPedestrian& SampleTail,V Inside) {
                FTransform BodyPose[10];
                for(auto& Bone:BodyPose) Bone=FTransform(FQuat::Identity,Inside);
                const V RunCm=V(421.*T,0.,0.)+(Takeoff-Inside)*PedestrianHeight;
                Runner.Model->SetWorldLocation(TackBase.TransformPositionNoScale(RunCm));
                Deform(SampleTail,TackScan,BodyPose,Lane->Time+T,Lane->Tune.Gravity);
            };
            AdvanceCoat(StreetTail,V::ZeroVector);
            AdvanceCoat(LocalTail,Takeoff);
            const auto& TackPanel=Runner.Model->GetProcMeshSection(0)->ProcVertexBuffer;
            if(TackPanel.Num()!=TackScan.P.Num()) {OK=false;break;}
            for(int i=0;i<TackPanel.Num();++i) {
                const V X=TackScan.P[i];
                if(X.X>=-.103||FMath::Abs(X.Y)>=.121) continue;
                const V AtBelt=TackPanel[i].Position-Takeoff;
                if(X.Z>.531&&X.Z<.57) BeltMiss=FMath::Max(BeltMiss,V::Dist(AtBelt,X)*PedestrianHeight);
                if(X.Z<=.465||X.Z>=.48) continue;
                ++FreeTacks;
                OriginMiss=FMath::Max(OriginMiss,V::Dist(AtBelt,StreetTail.Deformed[i])*PedestrianHeight);
                ToeLagCm=FMath::Max(ToeLagCm,(X.X-AtBelt.X)*PedestrianHeight);
            }
        }
        Runner.Model->SetWorldTransform(TackBase);
        UE_LOG(LogTemp,Display,TEXT("Street toe cloth %d Hz n %d frame %.5f cm free %.4f fixed %.5f cm"),
            TackHz,FreeTacks,OriginMiss,ToeLagCm,BeltMiss);
        OK&=FreeTacks>0&&OriginMiss<.01&&ToeLagCm>.5&&BeltMiss<.001;
    }
    // Give the same solved jacket two equivalent origins. Carry the
    // motion of the rear yoke first in the skeleton, then in the body
    // transform. A free panel must see the same street acceleration.
    for(double YokeSide:{-1.,1.}) {
        const auto& YokeScan=LoadScan(Runner.Id)[0];
        const auto YokeBase=Runner.Model->GetComponentTransform();
        static const FGait YokeTake;
        double PriorPull=0.;
        for(int YokeHz:{24,60,120}) {
            FPedestrian LocalCoat,WorldCoat;
            for(auto* Moving:{&LocalCoat,&WorldCoat}) {
                Moving->Id=Runner.Id;
                Moving->Model=Runner.Model;
                Moving->Speed=421.f;
            }
            const double MixGait=FMath::SmoothStep(381.,608.,double(LocalCoat.Speed));
            double FrameError=0.,PanelPull=0.,SewnError=0.;
            int FreePoints=0;
            FTransform Anchored[10];
            for(int j=0;j<=YokeHz/2;++j) {
                const double Elapsed=double(j)/YokeHz,Clock=.4+1.57*Elapsed;
                auto TurnFrom=[&](int Track,double Amount,int Axis){
                    return YokeSide*FMath::Lerp(YokeTake.At(FGait::Run,Clock,Track)[Axis],
                        YokeTake.At(FGait::Dash,Clock,Track)[Axis],Amount);
                };
                const double HipsTurn=TurnFrom(10,MixGait,0);
                const double RibsTurn=FMath::Lerp(TurnFrom(1,FMath::Lerp(MixGait,1.,.72),2),HipsTurn,.18);
                for(auto& Joint:Anchored) Joint=FTransform(FQuat(Up,HipsTurn));
                Anchored[0]=FTransform(FQuat(Up,RibsTurn));
                const V Hanger(-.092,0.,.747);
                const V OriginShift=Anchored[0].TransformPosition(Hanger)-Hanger;
                FTransform Rebased[10];
                for(int k=0;k<10;++k) Rebased[k]=FTransform(Anchored[k].GetRotation(),-OriginShift);
                const V RunCm(421.*Elapsed,0.,0.);
                Runner.Model->SetWorldLocation(YokeBase.TransformPositionNoScale(RunCm+OriginShift*PedestrianHeight));
                Deform(WorldCoat,YokeScan,Rebased,Lane->Time+Elapsed,Lane->Tune.Gravity);
                Runner.Model->SetWorldLocation(YokeBase.TransformPositionNoScale(RunCm));
                Deform(LocalCoat,YokeScan,Anchored,Lane->Time+Elapsed,Lane->Tune.Gravity);
                for(int i=0;i<YokeScan.P.Num();++i) if(LooseBack(YokeScan.P[i]))
                    FrameError=FMath::Max(FrameError,PedestrianHeight*V::Dist(LocalCoat.Deformed[i],WorldCoat.Deformed[i]+OriginShift));
            }
            FPedestrian Sewn;
            Sewn.Id=Runner.Id;
            Sewn.Model=Runner.Model;
            Sewn.Speed=421.f;
            Deform(Sewn,YokeScan,Anchored,Lane->Time+1.,Lane->Tune.Gravity);
            for(int i=0;i<YokeScan.P.Num();++i) {
                const V X=YokeScan.P[i];
                if(X.Z<=.57||X.Z>=.747||X.X>=0.) continue;
                const double Cm=PedestrianHeight*V::Dist(Sewn.Deformed[i],LocalCoat.Deformed[i]);
                if(!LooseBack(X)) SewnError=FMath::Max(SewnError,Cm);
                else if(X.X<-.092&&X.Z>.61&&X.Z<.70) {++FreePoints;PanelPull=FMath::Max(PanelPull,Cm);}
            }
            Runner.Model->SetWorldTransform(YokeBase);
            UE_LOG(LogTemp,Display,TEXT("Street yoke carry %.0f %d Hz free %d error %.5f pull %.4f fixed %.5f cm"),
                YokeSide,YokeHz,FreePoints,FrameError,PanelPull,SewnError);
            OK&=FreePoints>=8&&FrameError<.01&&PanelPull>1.&&PanelPull<3.&&SewnError<.001&&
                (YokeHz==24||FMath::Abs(PanelPull-PriorPull)<.1);
            PriorPull=PanelPull;
        }
    }
    // At the kerb the hip descends at 144 cm/s. Arrest the same
    // motion in the model and in the bones, then reverse the test.
    // A constant vertical speed must not lift or lower the panel.
    for(double DropSign:{-1.,1.}) {
        const auto& DropScan=LoadScan(Runner.Id)[0];
        const auto DropBase=Runner.Model->GetComponentTransform();
        double PriorLag=0.;
        for(int DropHz:{24,60,120}) {
            FPedestrian LocalDrop,WorldDrop;
            for(auto* Moving:{&LocalDrop,&WorldDrop}) {
                Moving->Id=Runner.Id;
                Moving->Model=Runner.Model;
                Moving->Speed=421.f;
            }
            double Steady=0.,DropLag=0.,DropError=0.,FixedError=0.,MaxSlip=0.;
            int Inverted=0;
            TArray<V> DropRest;
            for(int j=-2;j<=DropHz/12;++j) {
                const double T=double(j)/DropHz;
                const V RunCm(421.*T,0.,0.);
                const V Rise=Up*(144.*DropSign*FMath::Min(0.,T));
                FTransform DropPose[10];
                for(auto& Joint:DropPose) Joint=FTransform::Identity;
                Runner.Model->SetWorldLocation(DropBase.TransformPositionNoScale(RunCm+Rise));
                Deform(WorldDrop,DropScan,DropPose,Lane->Time+T,Lane->Tune.Gravity);
                for(auto& Joint:DropPose) Joint.SetTranslation(Rise/PedestrianHeight);
                Runner.Model->SetWorldLocation(DropBase.TransformPositionNoScale(RunCm));
                Deform(LocalDrop,DropScan,DropPose,Lane->Time+T,Lane->Tune.Gravity);
                if(j==-2) DropRest=WorldDrop.Deformed;
                for(int i=0;i<DropScan.P.Num();++i) {
                    const V X=DropScan.P[i];
                    if(X.Z<=.531||X.Z>=.8) continue;
                    const V Travel=(WorldDrop.Deformed[i]-DropRest[i])*PedestrianHeight;
                    if(!LooseBack(X)) {FixedError=FMath::Max(FixedError,Travel.Size());continue;}
                    const V Local=(LocalDrop.Deformed[i]-DropRest[i])*PedestrianHeight-Rise;
                    DropError=FMath::Max(DropError,V::Dist(Travel,Local));
                    if(j<=0) Steady=FMath::Max(Steady,Travel.Size());
                    else DropLag=FMath::Max(DropLag,DropSign*Travel.Z);
                    MaxSlip=FMath::Max(MaxSlip,Travel.Size());
                }
                for(int k:DropScan.HemFaces) {
                    const int A=DropScan.Index[k],B=DropScan.Index[k+1],C=DropScan.Index[k+2];
                    if(!LooseBack(DropScan.P[A])&&!LooseBack(DropScan.P[B])&&!LooseBack(DropScan.P[C])) continue;
                    auto Area=[&](const auto& Mesh){return (Mesh[B]-Mesh[A])^(Mesh[C]-Mesh[A]);};
                    Inverted+=(Area(DropRest)|Area(WorldDrop.Deformed))<0.;
                }
            }
            Runner.Model->SetWorldTransform(DropBase);
            UE_LOG(LogTemp,Display,TEXT("Street yoke drop %.0f %d Hz lag %.4f max %.4f steady %.5f origin %.5f fixed %.5f folds %d"),
                DropSign,DropHz,DropLag,MaxSlip,Steady,DropError,FixedError,Inverted);
            OK&=DropLag>1.&&MaxSlip<=.015*PedestrianHeight&&Steady<.001&&DropError<.01&&FixedError<.001&&
                !Inverted&&(DropHz==24||FMath::Abs(PriorLag-DropLag)<.1);
            PriorLag=DropLag;
        }
    }
    // The back seam turns about its middle. The leading panel
    // trails its hanger even with no translation of the midpoint.
    // 20 degrees in 1/6 s lies between the measured ribs and sockets.
    for(double SweepHand:{-1.,1.}) for(int PanelHz:{24,60,120}) {
        const auto& ShellScan=LoadScan(Runner.Id)[0];
        FPedestrian TurningCoat;
        TurningCoat.Id=Runner.Id;
        TurningCoat.Model=Runner.Model;
        TurningCoat.Speed=421.f;
        const V Hinge(-.092,0.,.747);
        FTransform Swivel;
        FTransform ShellPose[10];
        for(int Step=-2;Step<=PanelHz/6;++Step) {
            const double T=double(Step)/PanelHz;
            const FQuat Sweep(Up,FMath::DegreesToRadians(SweepHand*120.*FMath::Max(T,0.)));
            Swivel=FTransform(Sweep,Hinge-Sweep.RotateVector(Hinge));
            for(auto& Link:ShellPose) Link=Swivel;
            Deform(TurningCoat,ShellScan,ShellPose,Lane->Time+T,Lane->Tune.Gravity);
        }
        // The same material after a long offscreen gap has no momentum.
        const auto MovingShell=TurningCoat.Deformed;
        Deform(TurningCoat,ShellScan,ShellPose,Lane->Time+1.,Lane->Tune.Gravity);
        int RearPoints=0,Inversions=0;
        double Behind=0.,Seams=0.;
        for(int i=0;i<ShellScan.P.Num();++i) {
            const V X=ShellScan.P[i];
            if(X.Z<=.531||X.Z>=.8) continue;
            const V Shift=Swivel.InverseTransformVector(MovingShell[i]-TurningCoat.Deformed[i])*PedestrianHeight;
            if(X.Z<=.57||X.Z>=.747||X.X>=-.075||FMath::Abs(X.Y)>=.11) Seams=FMath::Max(Seams,Shift.Size());
            if(X.X>=-.092||X.Z<=.61||X.Z>=.70||X.Y*SweepHand>=-.066||X.Y*SweepHand<=-.10||
               ShellScan.Bones[i].R!=0||ShellScan.Weights[i].R!=255) continue;
            ++RearPoints;
            Behind-=Shift.X;
        }
        for(int k=0;k<ShellScan.Index.Num();k+=3) {
            const int A=ShellScan.Index[k],B=ShellScan.Index[k+1],C=ShellScan.Index[k+2];
            if(!LooseBack(ShellScan.P[A])&&!LooseBack(ShellScan.P[B])&&!LooseBack(ShellScan.P[C])) continue;
            auto Area=[&](const auto& Mesh){return (Mesh[B]-Mesh[A])^(Mesh[C]-Mesh[A]);};
            Inversions+=(Area(TurningCoat.Deformed)|Area(MovingShell))<0.;
        }
        Behind/=FMath::Max(1,RearPoints);
        UE_LOG(LogTemp,Display,TEXT("Street yoke sweep %.0f %d Hz rear %d lag %.4f fixed %.5f cm folds %d"),
            SweepHand,PanelHz,RearPoints,Behind,Seams,Inversions);
        OK&=RearPoints>=4&&Behind>.45&&Behind<2.64&&Seams<.001&&!Inversions;
    }
    // Isolate the last six degrees of a measured shoulder swing.
    // The ribs and belt stay still. Compare both sides of the actual
    // panel with the same final pose after its momentum has decayed.
    for(int BladeHz:{24,60,120}) for(int LeadingSide:{-1,1}) {
        const auto& Cloth=LoadScan(Runner.Id)[0];
        FPedestrian Moving;
        Moving.Id=Runner.Id;
        Moving.Model=Runner.Model;
        Moving.Speed=421.f;
        FTransform Links[10];
        for(auto& Link:Links) Link=FTransform::Identity;
        for(int k=-2;k<=BladeHz/6;++k) {
            const double T=double(k)/BladeHz;
            const FQuat Swing(Up,FMath::DegreesToRadians(-LeadingSide*36.*FMath::Max(.0,T)));
            for(int Arm:{3,7}) {
                const V Pivot(0.,Joints[Arm].Y*42./177.,Joints[Arm].Z);
                Links[Arm]=FTransform(Swing,Pivot-Swing.RotateVector(Pivot));
                Links[Arm+1]=Links[Arm];
            }
            Deform(Moving,Cloth,Links,Lane->Time+T,Lane->Tune.Gravity);
        }
        const auto Panel=Moving.Deformed;
        Deform(Moving,Cloth,Links,Lane->Time+1.,Lane->Tune.Gravity);
        double Lag=0.,Seam=0.;
        int Count=0;
        for(int i=0;i<Cloth.P.Num();++i) {
            const V X=Cloth.P[i];
            if(X.X>=-.075||X.Z<=.531||X.Z>=.8) continue;
            const V Shift=(Panel[i]-Moving.Deformed[i])*PedestrianHeight;
            if(!LooseBack(X)) Seam=FMath::Max(Seam,Shift.Size());
            if(X.X<-.092&&X.Z>.61&&X.Z<.70&&X.Y*LeadingSide>.066&&X.Y*LeadingSide<.10&&
               Cloth.Bones[i].R==0&&Cloth.Weights[i].R==255) {
                ++Count;
                Lag-=Shift.X;
            }
        }
        Lag/=FMath::Max(1,Count);
        UE_LOG(LogTemp,Display,TEXT("Street blade lead %d rate %d rear %d lag %.4f fixed %.5f cm"),LeadingSide,BladeHz,Count,Lag,Seam);
        OK&=Count>=4&&Lag>.05&&Lag<1.&&Seam<.001;
    }
    // The elbow can sweep through 50 degrees in four 24 Hz beats.
    // Hold the ribs and socket fixed. The rear sleeve lifts its seam,
    // leaving the loose panel behind, then the panel catches up.
    for(int SwingSide:{-1,1}) for(int SwingHz:{24,60,120}) {
        const auto& Cloth=LoadScan(Runner.Id)[0];
        FPedestrian Moving;
        Moving.Id=Runner.Id;
        Moving.Model=Runner.Model;
        Moving.Speed=421.f;
        FTransform Links[10];
        for(auto& Link:Links) Link=FTransform::Identity;
        const int Arm=SwingSide>0?7:3;
        const V Socket=Joints[Arm];
        TArray<V> AtStop;
        for(int k=-2;k<=SwingHz/3;++k) {
            const double T=double(k)/SwingHz;
            const FQuat Swing(V::RightVector,FMath::DegreesToRadians(50.*FMath::Clamp(6.*T,0.,1.)));
            Links[Arm]=FTransform(Swing,Socket-Swing.RotateVector(Socket));
            Links[Arm+1]=Links[Arm];
            Deform(Moving,Cloth,Links,Lane->Time+T,Lane->Tune.Gravity);
            if(k==SwingHz/6) AtStop=Moving.Deformed;
        }
        const auto Recovery=Moving.Deformed;
        Deform(Moving,Cloth,Links,Lane->Time+1.,Lane->Tune.Gravity);
        double Lift=0.,Lag=0.,Return=0.,Fixed=0.;
        int Hangers=0,Rear=0;
        for(int i=0;i<Cloth.PedestrianPoints;++i) {
            const V X=Cloth.P[i],Settled=Moving.Deformed[i];
            const double Across=SwingSide*X.Y;
            if(X.X>=-.075||X.Z<=.57||X.Z>=.8) continue;
            const V A=(AtStop[i]-Settled)*PedestrianHeight,B=(Recovery[i]-Settled)*PedestrianHeight;
            if(!LooseBack(X)) Fixed=FMath::Max(Fixed,FMath::Max(A.Size(),B.Size()));
            if(X.Z>=.747&&X.Z<.757&&FMath::Abs(Across-.11)<.01) {
                ++Hangers;
                Lift+=(Settled.Z-X.Z)*PedestrianHeight;
            }
            if(X.X<-.092&&X.Z>.61&&X.Z<.70&&Across>.015&&Across<.075&&
               Cloth.Bones[i].R==0&&Cloth.Weights[i].R==255) {
                ++Rear;
                Lag-=A.Z;
                Return+=B.Z;
            }
        }
        Lift/=FMath::Max(1,Hangers);
        Lag/=FMath::Max(1,Rear);
        Return/=FMath::Max(1,Rear);
        UE_LOG(LogTemp,Display,TEXT("Street sleeve recovery %d %d Hz seam %d rise %.4f rear %d lag %.4f return %.4f fixed %.5f cm"),
            SwingSide,SwingHz,Hangers,Lift,Rear,Lag,Return,Fixed);
        OK&=Hangers>0&&Lift>1.&&Rear>=4&&Lag>.15&&Return>.1&&Return<Lag&&Lag<.015*PedestrianHeight&&Fixed<.001;
    }
    // Replay the measured belt reversal through a 32 degree turn.
    // Infer the geometric change directly from published triangles.
    for(int PleatRate:{24,120}) for(double PleatSide:{-1.,1.}) {
        static const FGait PleatTake;
        const auto& DrapeScan=LoadScan(Runner.Id)[0];
        FPedestrian MovingCoat;
        MovingCoat.Id=Runner.Id;
        MovingCoat.Model=Runner.Model;
        MovingCoat.Speed=421.f;
        FTransform PleatPose[10];
        FQuat PleatTurn=FQuat::Identity;
        for(int Step=0;Step<=PleatRate/6;++Step) {
            const double T=double(Step)/PleatRate,Phase=.53+1.57*T;
            const double HipTurn=FMath::Lerp(PleatTake.At(FGait::Run,Phase,10).X,PleatTake.At(FGait::Dash,Phase,10).X,
                FMath::SmoothStep(381.,608.,double(MovingCoat.Speed)));
            PleatTurn=FQuat(Up,PleatSide*(HipTurn+FMath::DegreesToRadians(192.*T)));
            for(auto& PleatBone:PleatPose) PleatBone=FTransform(PleatTurn);
            Deform(MovingCoat,DrapeScan,PleatPose,Lane->Time+T,Lane->Tune.Gravity);
        }
        const auto& Drawn=MovingCoat.Model->GetProcMeshSection(0)->ProcVertexBuffer;
        if(Drawn.Num()!=DrapeScan.P.Num()) {OK=false;break;}
        TMap<V,V> BaseArea,FoldArea;
        TMap<int,V> Warp;
        for(int i=0;i<DrapeScan.P.Num();++i) {
            const V P=DrapeScan.P[i];
            if(P.X<-.092&&P.Z>.457&&P.Z<.531) {
                BaseArea.Add(P,V::ZeroVector);
                FoldArea.Add(P,V::ZeroVector);
                Warp.Add(i,V::ZeroVector);
            }
        }
        for(int k=0;k<DrapeScan.Index.Num();k+=3) {
            const int A=DrapeScan.Index[k],B=DrapeScan.Index[k+1],C=DrapeScan.Index[k+2];
            if(!Warp.Contains(A)&&!Warp.Contains(B)&&!Warp.Contains(C)) continue;
            const V Base=(DrapeScan.P[B]-DrapeScan.P[A])^(DrapeScan.P[C]-DrapeScan.P[A]);
            const V U=Drawn[B].Position-Drawn[A].Position,W=Drawn[C].Position-Drawn[A].Position;
            const auto UV1=DrapeScan.UV[B]-DrapeScan.UV[A],UV2=DrapeScan.UV[C]-DrapeScan.UV[A];
            const double Determinant=UV1^UV2;
            for(int j:{A,B,C}) if(auto* Axis=Warp.Find(j)) {
                BaseArea.FindChecked(DrapeScan.P[j])+=Base;
                FoldArea.FindChecked(DrapeScan.P[j])+=U^W;
                if(FMath::Abs(Determinant)>=1.e-10) *Axis+=((U*UV2.Y-W*UV1.Y)/Determinant).GetSafeNormal();
            }
        }
        double MaxShade=0.,MaxWeave=0.,PeakTurn=0.,ColdShade=0.;
        for(const auto& Corner:Warp) {
            const int i=Corner.Key;
            const V Point=DrapeScan.P[i];
            const V A=PleatTurn.RotateVector(BaseArea.FindChecked(Point).GetSafeNormal(1.e-20));
            const V B=FoldArea.FindChecked(Point).GetSafeNormal(1.e-20);
            const V Normal=FQuat::FindBetweenNormals(A,B).RotateVector(PleatTurn.RotateVector(DrapeScan.N[i]));
            const V Weave=V::VectorPlaneProject(Corner.Value,Normal).GetSafeNormal();
            MaxShade=FMath::Max(MaxShade,V::Dist(Drawn[i].Normal,Normal));
            MaxWeave=FMath::Max(MaxWeave,V::Dist(Drawn[i].Tangent.TangentX,Weave));
            PeakTurn=FMath::Max(PeakTurn,V::Dist(A,B));
            OK&=DrapeScan.Tangents[i].bFlipTangentY==Drawn[i].Tangent.bFlipTangentY;
        }
        Deform(MovingCoat,DrapeScan,PleatPose,Lane->Time+1.,Lane->Tune.Gravity);
        const auto& Cold=MovingCoat.Model->GetProcMeshSection(0)->ProcVertexBuffer;
        for(const auto& Corner:Warp) {
            const int i=Corner.Key;
            ColdShade=FMath::Max(ColdShade,V::Dist(Cold[i].Normal,PleatTurn.RotateVector(DrapeScan.N[i])));
            ColdShade=FMath::Max(ColdShade,V::Dist(Cold[i].Tangent.TangentX,PleatTurn.RotateVector(DrapeScan.Tangents[i].TangentX)));
        }
        UE_LOG(LogTemp,Display,TEXT("Street pleat light %d Hz side %.0f seam %d/%d arc %.4f normal %.6f tangent %.6f rest %.6f"),
            PleatRate,PleatSide,BaseArea.Num(),Warp.Num(),PeakTurn,MaxShade,MaxWeave,ColdShade);
        OK&=BaseArea.Num()>20&&BaseArea.Num()<Warp.Num()&&PeakTurn>.1&&MaxShade<.001&&MaxWeave<.001&&ColdShade<.001;
    }
    // Isolate the opposing belt and shoulder turn through one push
    // of the street sprint. Read the same rear pleat at two rates.
    // The leg and camera stay out of this comparison.
    for(double DashSide:{-1.,1.}) {
        static const FGait DashTake;
        const auto& DashScan=LoadScan(Runner.Id)[0];
        double DashLag=0.,PriorEdge=0.,PriorSweep=0.,PriorCross=0.;
        for(int DashHz:{24,60,120}) {
            FPedestrian DashCoat;
            DashCoat.Id=Runner.Id;
            DashCoat.Model=Runner.Model;
            DashCoat.Speed=421.f;
            const double MixRun=FMath::SmoothStep(381.,608.,double(DashCoat.Speed));
            FQuat DashBelt=FQuat::Identity;
            FTransform DashPose[10];
            for(int DashStep=0;DashStep<=DashHz/6;++DashStep) {
                const double DashTime=double(DashStep)/DashHz;
                const double DashClock=.4+1.57*DashTime;
                const double BeltTurn=DashSide*FMath::Lerp(DashTake.At(FGait::Run,DashClock,10).X,
                    DashTake.At(FGait::Dash,DashClock,10).X,MixRun);
                const double TopTurn=DashSide*FMath::Lerp(DashTake.At(FGait::Run,DashClock,1).Z,
                    DashTake.At(FGait::Dash,DashClock,1).Z,FMath::Lerp(MixRun,1.,.72));
                DashBelt=FQuat(Up,BeltTurn);
                for(auto& PivotBone:DashPose) PivotBone=FTransform(DashBelt);
                DashPose[0]=FTransform(FQuat(Up,FMath::Lerp(TopTurn,BeltTurn,.18)));
                Deform(DashCoat,DashScan,DashPose,Lane->Time+DashTime,Lane->Tune.Gravity);
            }
            const auto& PublishedDash=DashCoat.Model->GetProcMeshSection(0)->ProcVertexBuffer;
            if(PublishedDash.Num()!=DashScan.P.Num()) {OK=false;break;}
            int DashCount=0;
            double DashPull=0.,DashDrift=0.;
            for(int i=0;i<DashScan.P.Num();++i) {
                const V X=DashScan.P[i];
                if(X.Z<=.463||X.Z>=.51||X.Y*DashSide>=-.028||X.Y*DashSide<=-.091) continue;
                const V Delta=(DashBelt.UnrotateVector(PublishedDash[i].Position)-X)*PedestrianHeight;
                if(X.X>-.104&&X.X<-.096) {DashPull-=Delta.X;++DashCount;}
                if(X.X>=-.092&&X.X<-.07) DashDrift=FMath::Max(DashDrift,Delta.Size());
            }
            DashPull/=FMath::Max(1,DashCount);
            UE_LOG(LogTemp,Display,TEXT("Street sprint pleat %.0f %d Hz points %d lag %.4f fixed %.5f cm"),
                DashSide,DashHz,DashCount,DashPull,DashDrift);
            OK&=DashCount>=6&&DashPull>0.&&DashDrift<.001&&(DashHz==24||FMath::Abs(DashPull-DashLag)<.1);
            if(DashHz==24) DashLag=DashPull;
            // Measure the visible silhouette in the belt frame. Neither
            // rotating the torso nor moving the hidden back seam can pass.
            int EdgeSamples=0,FixedSamples=0;
            double AlongEdge=0.,EdgePeak=0.,EdgeExcess=0.;
            double EdgeRest=0.,EdgeLive=0.,FixedRim=0.,ThreadError=0.;
            for(int i=0;i<DashScan.P.Num();++i) {
                const V X=DashScan.P[i];
                const int RimBone=DashScan.Bones[i].R;
                if(X.Z<=.463||X.Z>=.493||X.X>=.02||FMath::Abs(X.Y)<=.117||
                    (RimBone!=0&&RimBone!=1&&RimBone!=5)) continue;
                const V Rim=DashBelt.UnrotateVector(PublishedDash[i].Position);
                if(X.Y*DashSide<0.) {
                    ++FixedSamples;
                    FixedRim=FMath::Max(FixedRim,V::Dist(X,Rim)*PedestrianHeight);
                    continue;
                }
                ++EdgeSamples;
                // The free side is swept backwards by this belt turn.
                // Measure forward slip in the belt frame, separately from
                // the existing lateral spread and stitch-length checks.
                const double Follow=(Rim.X-X.X)*PedestrianHeight;
                AlongEdge+=Follow;
                EdgePeak=FMath::Max(EdgePeak,Follow);
                EdgeExcess=FMath::Max(EdgeExcess,V::Dist(X,Rim)-(FMath::Abs(X.Y)-.117));
                EdgeRest=FMath::Max(EdgeRest,X.Y*DashSide);
                EdgeLive=FMath::Max(EdgeLive,Rim.Y*DashSide);
                const V Stitch(X.X,.117*DashSide,.531);
                ThreadError=FMath::Max(ThreadError,FMath::Abs(V::Dist(X,Stitch)-V::Dist(Rim,Stitch))*PedestrianHeight);
            }
            const double EdgeLag=(EdgeLive-EdgeRest)*PedestrianHeight;
            UE_LOG(LogTemp,Display,TEXT("Street skirt %.0f %d Hz points %d opposite %d width %.4f fixed %.5f arc %.5f cm"),
                DashSide,DashHz,EdgeSamples,FixedSamples,EdgeLag,FixedRim,ThreadError);
            OK&=EdgeSamples>=12&&FixedSamples>=12&&EdgeLag>1.&&EdgeLag<2.1&&FixedRim<.001&&ThreadError<.001&&
                (DashHz==24||FMath::Abs(PriorEdge-EdgeLag)<.1);
            if(DashHz==24) PriorEdge=EdgeLag;
            AlongEdge/=FMath::Max(EdgeSamples,1);
            // Hold the final skeleton for one film interval. The panel
            // must retain some motion and return toward its resting line.
            Deform(DashCoat,DashScan,DashPose,Lane->Time+5./24.,Lane->Tune.Gravity);
            const auto& ReleasedRim=DashCoat.Model->GetProcMeshSection(0)->ProcVertexBuffer;
            double EdgeReturn=0.;
            for(int i=0;i<DashScan.P.Num();++i) {
                const V X=DashScan.P[i];
                if(X.Z<=.463||X.Z>=.493||X.Y*DashSide<=.117||!SidePleat(DashScan,i)) continue;
                EdgeReturn+=(DashBelt.UnrotateVector(ReleasedRim[i].Position).X-X.X)*PedestrianHeight;
            }
            EdgeReturn/=FMath::Max(EdgeSamples,1);
            UE_LOG(LogTemp,Display,TEXT("Street skirt sweep %.0f %d Hz forward %.4f peak %.4f return %.4f excess %.5f cm"),
                DashSide,DashHz,AlongEdge,EdgePeak,EdgeReturn,EdgeExcess*PedestrianHeight);
            OK&=AlongEdge>.2&&EdgePeak>1.&&EdgeExcess*PedestrianHeight<.001&&EdgeReturn>.05&&EdgeReturn<AlongEdge&&
                (DashHz==24||FMath::Abs(AlongEdge-PriorSweep)<.1);
            if(DashHz==24) PriorSweep=AlongEdge;

            // Start three keys after the opposite foot lands. A quarter
            // second later the loose back has crossed the centreline.
            // Compare the published silhouette at the same physical time.
            FPedestrian EdgeCoat;
            EdgeCoat.Id=Runner.Id;
            EdgeCoat.Model=Runner.Model;
            EdgeCoat.Speed=DashCoat.Speed;
            double CrossStart=0.;
            for(int CrossStep=0;CrossStep<=DashHz/4;++CrossStep) {
                const double CrossTime=double(CrossStep)/DashHz;
                const double CrossPhase=.5+3./FGait::Poses+1.57*CrossTime;
                const double CrossAngle=FMath::Lerp(DashTake.At(FGait::Run,CrossPhase,10).X,
                    DashTake.At(FGait::Dash,CrossPhase,10).X,MixRun);
                DashBelt=FQuat(Up,DashSide*CrossAngle);
                for(auto& CrossBone:DashPose) CrossBone=FTransform(DashBelt);
                if(CrossStep==DashHz/4) CrossStart=EdgeCoat.HemSwing.X*DashSide*PedestrianHeight;
                Deform(EdgeCoat,DashScan,DashPose,Lane->Time+CrossTime,Lane->Tune.Gravity);
            }
            const auto& CrossRim=EdgeCoat.Model->GetProcMeshSection(0)->ProcVertexBuffer;
            if(CrossRim.Num()!=DashScan.P.Num()) {OK=false;break;}
            double CrossRest=0.,CrossLive=0.,CrossFixed=0.,CrossSeam=0.;
            int CrossFree=0,CrossBack=0;
            for(int i=0;i<DashScan.P.Num();++i) {
                const V X=DashScan.P[i];
                const int CrossLead=DashScan.Bones[i].R;
                if(X.Z<=.463||X.Z>=.493||X.X>=.02||FMath::Abs(X.Y)<=.117||
                    (CrossLead!=0&&CrossLead!=1&&CrossLead!=5)) continue;
                const V At=DashBelt.UnrotateVector(CrossRim[i].Position);
                if(X.Y*DashSide>0.) {
                    ++CrossBack;
                    CrossFixed=FMath::Max(CrossFixed,V::Dist(X,At)*PedestrianHeight);
                } else {
                    ++CrossFree;
                    CrossRest=FMath::Max(CrossRest,-DashSide*X.Y);
                    CrossLive=FMath::Max(CrossLive,-DashSide*At.Y);
                    const V CrossStitch(X.X,-.117*DashSide,.531);
                    CrossSeam=FMath::Max(CrossSeam,FMath::Abs(V::Dist(X,CrossStitch)-V::Dist(At,CrossStitch))*PedestrianHeight);
                }
            }
            const double CrossSwing=-EdgeCoat.HemSwing.X*DashSide*PedestrianHeight;
            const double CrossCm=(CrossLive-CrossRest)*PedestrianHeight;
            UE_LOG(LogTemp,Display,TEXT("Street skirt reversal %.0f %d Hz back %.4f to %.4f edge %.4f fixed %.5f arc %.5f cm"),
                DashSide,DashHz,CrossStart,-CrossSwing,CrossCm,CrossFixed,CrossSeam);
            OK&=CrossFree>=12&&CrossBack>=12&&(DashHz!=24||CrossStart>0.)&&CrossSwing>.8&&
                CrossCm>0.&&CrossCm<=CrossSwing&&CrossFixed<.001&&CrossSeam<.001&&
                (DashHz==24||FMath::Abs(PriorCross-CrossCm)<.1);
            if(DashHz==24) PriorCross=CrossCm;
        }
    }
    // Rotate the belt over an eighth of a second and hold it there.
    // The hem carries its lateral momentum across the settled belt.
    // Compare the same physical instant at two skin update rates.
    for(double SwingSide:{-1.,1.}) {
        double PriorSwing=0.;
        for(int SwingHz:{24,120}) {
            FPedestrian ClothRun;
            ClothRun.Id=Runner.Id;
            ClothRun.Model=Runner.Model;
            ClothRun.Speed=421.f;
            const auto& ClothScan=LoadScan(ClothRun.Id)[0];
            FTransform SweepPose[10];
            double FirstLag=0.,ReturnLag=0.,Drift=0.;
            int Samples=0;
            for(int Sample=0;Sample<=7*SwingHz/24;++Sample) {
                const double T=double(Sample)/SwingHz;
                const double Yaw=SwingSide*FMath::DegreesToRadians(12.5)*FMath::Sin(.5*UE_DOUBLE_PI*FMath::Min(1.,8.*T));
                const FQuat Rotation(Up,Yaw);
                for(auto& Joint:SweepPose) Joint=FTransform(Rotation);
                Deform(ClothRun,ClothScan,SweepPose,Lane->Time+T,Lane->Tune.Gravity);
                if(Sample!=SwingHz/8&&Sample!=7*SwingHz/24) continue;
                double Offset=0.;
                Samples=0;
                for(int i=0;i<ClothScan.P.Num();++i) {
                    const V X=ClothScan.P[i];
                    if(X.X>-.102||FMath::Abs(X.Y)<=.028||FMath::Abs(X.Y)>=.091) continue;
                    const V Delta=(Rotation.UnrotateVector(ClothRun.Deformed[i])-X)*PedestrianHeight;
                    if(X.Z>.463&&X.Z<.48) {
                        Offset+=SwingSide*Delta.Y;
                        ++Samples;
                    } else if(X.Z>.531&&X.Z<.57) Drift=FMath::Max(Drift,Delta.Size());
                }
                (Sample==SwingHz/8?FirstLag:ReturnLag)=Offset/FMath::Max(1,Samples);
            }
            UE_LOG(LogTemp,Display,TEXT("Street swing %.0f %d Hz points %d lag %.4f return %.4f seam %.5f cm"),
                SwingSide,SwingHz,Samples,FirstLag,ReturnLag,Drift);
            OK&=Samples>=6&&FirstLag>.3&&ReturnLag<-.2&&Drift<.001&&
                (SwingHz==24||FMath::Abs(ReturnLag-PriorSwing)<.1);
            PriorSwing=ReturnLag;
        }
    }
    // A turn loads the hanging panel even as a planted boot brakes
    // the runner. Adding constant street velocity must not change its
    // response to the same moving anchor in a still-air model.
    for(double BrakeTurn:{-1.,1.}) {
        const auto& BrakeScan=LoadScan(Runner.Id)[0];
        const auto BrakeBasis=Runner.Model->GetComponentTransform();
        FTransform BrakePose[10];
        for(auto& Joint:BrakePose) Joint=FTransform::Identity;
        double PriorBrakeLag=0.;
        for(int BrakeHz:{24,120}) {
            double FastLag=0.;
            for(float StreetDrift:{421.f,62.7f}) {
                FPedestrian BrakeCoat;
                BrakeCoat.Id=Runner.Id;
                BrakeCoat.Model=Runner.Model;
                BrakeCoat.Speed=StreetDrift;
                for(int TickCoat=0;TickCoat<=BrakeHz/6;++TickCoat) {
                    const double T=double(TickCoat)/BrakeHz;
                    BrakeCoat.Model->SetWorldLocationAndRotation(
                        BrakeBasis.TransformPositionNoScale(V(StreetDrift*T,0.,0.)),
                        BrakeBasis.GetRotation()*FQuat(Up,FMath::DegreesToRadians(BrakeTurn*312.*T)));
                    Deform(BrakeCoat,BrakeScan,BrakePose,Lane->Time+T,Lane->Tune.Gravity);
                }
                const auto& HemDraw=BrakeCoat.Model->GetProcMeshSection(0)->ProcVertexBuffer;
                double OuterLag=0.,FixedError=0.;
                int OuterCount=0;
                for(int i=0;i<BrakeScan.P.Num();++i) {
                    const V X=BrakeScan.P[i],Shift=(HemDraw[i].Position-X)*PedestrianHeight;
                    if(X.X<-.102&&X.Z>.463&&X.Z<.48&&FMath::Abs(X.Y)>.028&&FMath::Abs(X.Y)<.091) {
                        OuterLag+=BrakeTurn*Shift.Y;
                        ++OuterCount;
                    }
                    if(X.Z>=.531&&X.Z<.57&&X.X<-.09) FixedError=FMath::Max(FixedError,Shift.Size());
                }
                OuterLag/=FMath::Max(1,OuterCount);
                if(StreetDrift>400.f) FastLag=OuterLag;
                UE_LOG(LogTemp,Display,TEXT("Street brake turn %.0f %d Hz speed %.1f lag %.4f fast %.4f seam %.5f cm"),
                    BrakeTurn,BrakeHz,StreetDrift,OuterLag,FastLag,FixedError);
                OK&=OuterCount>=6&&OuterLag>1.&&OuterLag<4.&&FMath::Abs(OuterLag-FastLag)<.01&&
                    FixedError<.001&&(BrakeHz==24||FMath::Abs(OuterLag-PriorBrakeLag)<.1);
                PriorBrakeLag=OuterLag;
            }
        }
        Runner.Model->SetWorldTransform(BrakeBasis);
    }
    // The same turn can come from the solved pelvis or the heading
    // of the model on the road. Compare the free panel in one frame,
    // including the two steps after the heading stops changing.
    for(double TurnSide:{-1.,1.}) {
        FPedestrian TurningCoat,StraightCoat;
        for(auto* SampleCoat:{&TurningCoat,&StraightCoat}) {
            SampleCoat->Id=Runner.Id;
            SampleCoat->Model=Runner.Model;
            SampleCoat->Speed=421.f;
        }
        const auto& TurnScan=LoadScan(Runner.Id)[0];
        const FQuat CoatBasis=Runner.Model->GetComponentQuat();
        double PanelError=0.,PanelTravel=0.,PanelSeam=0.;
        int PanelFolds=0;
        for(int StepCoat=0;StepCoat<=6;++StepCoat) {
            const FQuat PanelTurn(Up,FMath::DegreesToRadians(TurnSide*8.*FMath::Min(4,StepCoat)));
            FTransform FixedJoints[10],TurnJoints[10];
            for(int j=0;j<10;++j) {
                FixedJoints[j]=FTransform::Identity;
                TurnJoints[j]=FTransform(PanelTurn);
            }
            const double CoatClock=Lane->Time+Dt*StepCoat;
            Deform(StraightCoat,TurnScan,TurnJoints,CoatClock,Lane->Tune.Gravity);
            Runner.Model->SetWorldRotation(CoatBasis*PanelTurn);
            Deform(TurningCoat,TurnScan,FixedJoints,CoatClock,Lane->Tune.Gravity);
            Runner.Model->SetWorldRotation(CoatBasis);
            for(int i=0;i<TurnScan.P.Num();++i) {
                const V X=TurnScan.P[i];
                if(X.Z<.45||X.Z>.56||X.X>-.09) continue;
                const V Moved=TurningCoat.Deformed[i];
                PanelError=FMath::Max(PanelError,V::Dist(PanelTurn.RotateVector(Moved),StraightCoat.Deformed[i])*PedestrianHeight);
                if(X.Z>=.531) PanelSeam=FMath::Max(PanelSeam,V::Dist(X,Moved)*PedestrianHeight);
                if(X.Z>.463&&X.Z<.48&&X.X<-.102)
                    PanelTravel=FMath::Max(PanelTravel,(Moved.Y-X.Y)*TurnSide*PedestrianHeight);
            }
            for(int i=0;i<TurnScan.Index.Num();i+=3) {
                const int A=TurnScan.Index[i],B=TurnScan.Index[i+1],C=TurnScan.Index[i+2];
                const V X=TurnScan.P[A];
                if(X.X>-.075||X.Z<.44||X.Z>.55) continue;
                auto TurnFace=[&](const TArray<V>& Mesh) {return (Mesh[B]-Mesh[A])^(Mesh[C]-Mesh[A]);};
                PanelFolds+=(TurnFace(TurnScan.P)|TurnFace(TurningCoat.Deformed))<0.;
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Street panel %.0f frame %.5f travel %.3f seam %.5f cm folds %d"),
            TurnSide,PanelError,PanelTravel,PanelSeam,PanelFolds);
        OK&=PanelError<.01&&PanelTravel>1.&&PanelSeam<.001&&!PanelFolds;
    }
    // Opposing thigh arcs beneath the same untucked panel. A whole
    // trouser leg may swing away, but the rear seam cannot go with it.
    for(int Lead:{1,5}) {
        const auto& Coat=LoadScan(Runner.Id)[0];
        FTransform HipPose[10];
        for(auto& Joint:HipPose) Joint=FTransform::Identity;
        for(int Thigh:{1,5}) {
            const FQuat Swing(V::RightVector,FMath::DegreesToRadians(Thigh==Lead?-45.:15.));
            HipPose[Thigh]=FTransform(Swing,Joints[Thigh]-Swing.RotateVector(Joints[Thigh]));
        }
        Deform(Runner,Coat,HipPose,Lane->Time,Lane->Tune.Gravity);
        // The turning skirt check moves both thighs with the belt.
        // The same side seam must stay on the belt when one leg lifts.
        const auto& SewnRim=Runner.Model->GetProcMeshSection(0)->ProcVertexBuffer;
        if(SewnRim.Num()!=Coat.P.Num()) {OK=false;break;}
        double CornerPull=0.;
        int CornerSamples=0;
        auto OuterSeam=[&](int i) {
            const V X=Coat.P[i];
            const int Bone=Coat.Bones[i].R;
            return X.Z>.463&&X.Z<.493&&X.X<-.02&&X.Y*(Lead==5?1.:-1.)>.117&&
                (Bone==0||Bone==1||Bone==5);
        };
        double Pull=0.,Stretch=0.,LegError=0.;
        int Seam=0,Leg=0,Folds=0;
        for(int i=0;i<Coat.P.Num();++i) {
            const V X=Coat.P[i];
            if(OuterSeam(i)) {
                ++CornerSamples;
                CornerPull=FMath::Max(CornerPull,(X.Z-SewnRim[i].Position.Z)*PedestrianHeight);
                OK&=Runner.Normals[i].IsNormalized()&&
                    FMath::Abs(Runner.Normals[i]|Runner.ClothTangents[i].TangentX)<.001;
            }
            if(X.X<-.102&&X.Z>.463&&X.Z<.48&&FMath::Abs(X.Y)>.028&&FMath::Abs(X.Y)<.091) {
                Pull=FMath::Max(Pull,(X.Z-Runner.Deformed[i].Z)*PedestrianHeight);
                OK&=Runner.Normals[i].IsNormalized()&&
                    FMath::Abs(Runner.Normals[i]|Runner.ClothTangents[i].TangentX)<.001;
            }
            if(Coat.Bones[i].R==Lead&&Coat.Weights[i].R==255&&X.Z>.335&&X.Z<.396) {
                ++Leg;
                LegError=FMath::Max(LegError,V::Dist(HipPose[Lead].TransformPosition(X),Runner.Deformed[i])*PedestrianHeight);
            }
        }
        auto Rear=[](V X) {return X.X<-.10&&X.Z>.463&&X.Z<.48;};
        for(int i=0;i<Coat.Index.Num();i+=3) {
            const int A=Coat.Index[i],B=Coat.Index[i+1],C=Coat.Index[i+2];
            if(!Rear(Coat.P[A])&&!Rear(Coat.P[B])&&!Rear(Coat.P[C])&&
               !OuterSeam(A)&&!OuterSeam(B)&&!OuterSeam(C)) continue;
            auto Face=[&](const TArray<V>& Mesh) {return (Mesh[B]-Mesh[A])^(Mesh[C]-Mesh[A]);};
            Folds+=(Face(Coat.P)|Face(Runner.Deformed))<0.;
            for(int j=0;j<3;++j) {
                const int U=Coat.Index[i+j],W=Coat.Index[i+(j+1)%3];
                if(!Rear(Coat.P[U])||!Rear(Coat.P[W])||Coat.P[U].Y*Coat.P[W].Y>=0.) continue;
                ++Seam;
                Stretch=FMath::Max(Stretch,V::Dist(Runner.Deformed[U],Runner.Deformed[W])/V::Dist(Coat.P[U],Coat.P[W]));
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Street seam lead %d edges %d stretch %.3f pull %.3f cm folds %d trouser %d error %.5f cm"),
            Lead,Seam,Stretch,Pull,Folds,Leg,LegError);
        OK&=Seam>0&&Stretch<1.5&&Pull<3.&&!Folds&&Leg>0&&LegError<.001;
        UE_LOG(LogTemp,Display,TEXT("Street skirt stance lead %d samples %d pull %.4f cm"),Lead,CornerSamples,CornerPull);
        OK&=CornerSamples>0&&CornerPull<3.;
    }
    // The full sprint separates the shoulder sockets from the ribs
    // by about six degrees. Isolate that arc on the actual jacket,
    // subtracting the motion already supplied by each sleeve.
    {
        const auto& Coat=LoadScan(Runner.Id)[0];
        FTransform TestPose[10];
        for(auto& Joint:TestPose) Joint=FTransform::Identity;
        Deform(Runner,Coat,TestPose,Lane->Time,Lane->Tune.Gravity);
        const TArray<V> Straight=Runner.Deformed;
        // A shared turn has no elbow roll relative to the chest. Sample
        // both sides above the socket, past the sleeve's transition band.
        for(double Degrees:{-10.,10.}) {
            const FQuat Common(Up,FMath::DegreesToRadians(Degrees));
            FTransform Together[10];
            for(auto& Joint:Together) Joint=FTransform(Common);
            Deform(Runner,Coat,Together,Lane->Time,Lane->Tune.Gravity);
            double SlipCm=0.;
            int Covered[2]{};
            for(int i=0;i<Coat.P.Num();++i) {
                const V X=Coat.P[i];
                if(X.Z>=.84||X.Z<Joints[3].Z||FMath::Abs(X.Y)<=Joints[7].Y) continue;
                const int Side=X.Y>0.,Link=3+4*Side;
                const V Out=(Joints[Link+1]-Joints[Link]).GetSafeNormal();
                if(((Joints[Link]-X)|Out)*PedestrianHeight<3.) continue;
                ++Covered[Side];
                SlipCm=FMath::Max(SlipCm,V::Dist(Common.RotateVector(Straight[i]),Runner.Deformed[i])*PedestrianHeight);
                OK&=Runner.Normals[i].IsNormalized()&&
                    FMath::Abs(Runner.Normals[i]|Runner.ClothTangents[i].TangentX)<.001;
            }
            UE_LOG(LogTemp,Display,TEXT("Street cap turn %.0f samples %d %d slip %.5f cm"),
                Degrees,Covered[0],Covered[1],SlipCm);
            OK&=Covered[0]>0&&Covered[1]>0&&SlipCm<.001;
        }
        for(double Turn:{-.105,.105}) {
            const FQuat Swing(Up,Turn);
            for(int Arm:{3,7}) {
                const V Travel=Swing.RotateVector(Joints[Arm])-Joints[Arm];
                TestPose[Arm].SetLocation(Travel);
                TestPose[Arm+1].SetLocation(Travel);
            }
            Deform(Runner,Coat,TestPose,Lane->Time,Lane->Tune.Gravity);
            TArray<V> Extra;
            Extra.Reserve(Straight.Num());
            double Drive[2]{},SideTravel[2]{},FixedDrift=0.,Seam=0.;
            double YokeDrive[2]{},YokeTravel[2]{};
            // Measure actual face motion beneath the atlas, independently
            // of the binding tables. Compare the same rear shoulder corners.
            struct FYokePlane {V Rest=V::ZeroVector,Live=V::ZeroVector;};
            TMap<int,FYokePlane> ClothPlanes;
            int YokeCount[2]{};
            // The socket translated, but the arm has no extra roll. Beyond
            // the 6 cm seam the rest of the cap belongs to the collarbone.
            const FQuat CapTurn(Up,FMath::Atan2(FMath::Sin(Turn),FMath::Cos(Turn)-42./177.));
            int CapSamples[2]{};
            double CapError[2]{};
            int Count[2]{};
            for(int i=0;i<Straight.Num();++i) {
                const auto B=Coat.Bones[i],W=Coat.Weights[i];
                const V X=Coat.P[i];
                auto Weighted=[&](uint8 Joint,uint8 Weight) {
                    return Weight&&Joint<10?TestPose[Joint].GetLocation()*(Weight/255.):V::ZeroVector;
                };
                const V Plain=Weighted(B.R,W.R)+Weighted(B.G,W.G)+Weighted(B.B,W.B)+Weighted(B.A,W.A);
                const V Change=Runner.Deformed[i]-Straight[i]-Plain;
                Extra.Add(Change);
                const double Width=FMath::Abs(X.Y);
                if(X.Z>.747&&X.Z<.81&&X.X<-.025&&Width>.045&&Width<.105&&B.R==0&&W.R>127&&
                    (B.G==3||B.G==7)&&W.G) ClothPlanes.Add(i);
                if(Width>Joints[7].Y+3./PedestrianHeight&&X.Z>.798&&X.Z<.84) {
                    auto Panel=[](uint8 Link,uint8 Portion) {return Link==0||Link==9?int(Portion):0;};
                    const int Trim=Panel(B.R,W.R)+Panel(B.G,W.G)+Panel(B.B,W.B)+Panel(B.A,W.A);
                    if(Trim>0&&Trim<255) {
                        const int Side=X.Y>0.;
                        const V Root(0.,Joints[3+4*Side].Y*(42./177.),Joints[3].Z);
                        const V Expected=(CapTurn.RotateVector(X-Root)-(X-Root))*(Trim/255.);
                        ++CapSamples[Side];
                        CapError[Side]=FMath::Max(CapError[Side],V::Dist(Expected,Change)*PedestrianHeight);
                    }
                }
                if(X.Z>.718&&X.Z<.769&&X.X<-.025&&Width>.045&&Width<.105&&B.R==0&&W.R>127) {
                    const int Side=X.Y>0.;
                    ++Count[Side];
                    Drive[Side]-=FMath::Sign(Turn*X.Y)*Change.X*PedestrianHeight;
                    SideTravel[Side]-=FMath::Sign(Turn)*Change.Y*PedestrianHeight;
                    OK&=Runner.Normals[i].IsNormalized()&&
                        FMath::Abs(Runner.Normals[i]|Runner.ClothTangents[i].TangentX)<.001;
                }
                // The yoke crosses the shoulder line. Its upper half must
                // still carry the blade before the cloth meets the collar.
                if(X.Z>Joints[3].Z&&X.Z<.795&&X.X<-.025&&Width>.045&&Width<.105&&B.R==0&&W.R>127) {
                    const int Side=X.Y>0.;
                    ++YokeCount[Side];
                    YokeDrive[Side]-=FMath::Sign(Turn*X.Y)*Change.X*PedestrianHeight;
                    YokeTravel[Side]-=FMath::Sign(Turn)*Change.Y*PedestrianHeight;
                    OK&=Runner.Normals[i].IsNormalized()&&
                        FMath::Abs(Runner.Normals[i]|Runner.ClothTangents[i].TangentX)<.001;
                }
                if((X.Z>.81&&Width<.045)||(X.Z>.755&&X.X>0.&&Width<.075)||
                    (X.Z>.47&&X.Z<.53&&Width<.07)) FixedDrift=FMath::Max(FixedDrift,Change.Size()*PedestrianHeight);
            }
            for(int i=0;i<Coat.Index.Num();++i) {
                const int A=Coat.Index[i],B=Coat.Index[i%3==2?i-2:i+1];
                if(Coat.P[A].Z<.68||Coat.P[B].Z<.68) continue;
                Seam=FMath::Max(Seam,V::Dist(Extra[A],Extra[B])/FMath::Max(1./PedestrianHeight,V::Dist(Coat.P[A],Coat.P[B])));
            }
            for(int k=0;k<Coat.Index.Num();k+=3) {
                const int* Tri=Coat.Index.GetData()+k;
                auto Area=[&](const TArray<V>& Mesh) {
                    return (Mesh[Tri[2]]-Mesh[Tri[0]])^(Mesh[Tri[1]]-Mesh[Tri[0]]);
                };
                for(int j=0;j<3;++j) if(auto* FacePlane=ClothPlanes.Find(Tri[j])) {
                    FacePlane->Rest+=Area(Coat.P);
                    FacePlane->Live+=Area(Runner.Deformed);
                }
            }
            double ClothArc[2]{},ShadedArc[2]{},Skew[2]{};
            for(const auto& Probe:ClothPlanes) {
                const int i=Probe.Key,Side=Coat.P[i].Y>0.;
                FYokePlane SmoothPatch;
                for(const auto& Other:ClothPlanes)
                    if(Coat.P[i]==Coat.P[Other.Key]&&Coat.N[i]==Coat.N[Other.Key]) {
                        SmoothPatch.Rest+=Other.Value.Rest;
                        SmoothPatch.Live+=Other.Value.Live;
                    }
                const V From=SmoothPatch.Rest.GetSafeNormal(1.e-20),To=SmoothPatch.Live.GetSafeNormal(1.e-20);
                if(From.IsZero()||To.IsZero()) continue;
                ClothArc[Side]+=V::DistSquared(From,To);
                ShadedArc[Side]+=V::DistSquared(Coat.N[i],Runner.Normals[i]);
                Skew[Side]=FMath::Max(Skew[Side],FMath::Abs((From|Coat.N[i])-(To|Runner.Normals[i])));
                OK&=Runner.ClothTangents[i].bFlipTangentY==Coat.Tangents[i].bFlipTangentY&&
                    FMath::Abs(Runner.Normals[i]|Runner.ClothTangents[i].TangentX)<.001;
            }
            for(int Side:{0,1}) {
                UE_LOG(LogTemp,Display,TEXT("Street yoke shade %.3f side %d face %.6f lit %.6f skew %.7f"),
                    Turn,Side,ClothArc[Side],ShadedArc[Side],Skew[Side]);
                // A custom normal keeps its offset from the same material
                // surface while the sleeve pulls obliquely on the back.
                OK&=ClothArc[Side]>0.&&ShadedArc[Side]>.8*ClothArc[Side]&&Skew[Side]<.0001;
                const double Advance=Drive[Side]/FMath::Max(1,Count[Side]);
                const double Across=SideTravel[Side]/FMath::Max(1,Count[Side]);
                UE_LOG(LogTemp,Display,TEXT("Street blade %.3f side %d count %d travel %.3f across %.3f anchor %.5f seam %.3f"),
                    Turn,Side,Count[Side],Advance,Across,FixedDrift,Seam);
                OK&=Count[Side]>0&&Advance>.1&&Across>.16&&FixedDrift<.001&&Seam<.4;
                const double TopDrive=YokeDrive[Side]/FMath::Max(1,YokeCount[Side]);
                const double TopTravel=YokeTravel[Side]/FMath::Max(1,YokeCount[Side]);
                UE_LOG(LogTemp,Display,TEXT("Street yoke drive %.3f side %d count %d travel %.3f across %.3f"),
                    Turn,Side,YokeCount[Side],TopDrive,TopTravel);
                OK&=YokeCount[Side]>0&&TopDrive>.1&&TopTravel>.16;
                UE_LOG(LogTemp,Display,TEXT("Street cap seam %.3f side %d samples %d miss %.5f cm"),
                    Turn,Side,CapSamples[Side],CapError[Side]);
                OK&=CapSamples[Side]>0&&CapError[Side]<.001;
            }
        }
        // At opposite peaks of arm drive the upper sleeve should turn
        // past the ribs toward its socket. Subtract the scan's own skew.
        for(int Sign:{1,-1}) {
            static const FGait SleeveTake;
            const double RibYaw=FMath::DegreesToRadians(10.*Sign);
            const double LineYaw=FMath::DegreesToRadians(16.*Sign);
            const FQuat RibPose=FQuat(Up,RibYaw)*FQuat(V::RightVector,FMath::DegreesToRadians(14.));
            const FQuat SocketPose(Up,LineYaw);
            FTransform SprintPose[10];
            for(auto& Joint:SprintPose) Joint=FTransform::Identity;
            SprintPose[0]=FTransform(RibPose,Joints[0]-RibPose.RotateVector(Joints[0]));
            SprintPose[9].SetLocation(SprintPose[0].TransformPosition(Joints[9])-Joints[9]);
            for(int Arm:{3,7}) {
                const V Span=V::RightVector*Joints[Arm].Y;
                const V Pivot=SprintPose[0].TransformPosition(Joints[Arm]-Span)+SocketPose.RotateVector(Span);
                const V Direction=SleeveTake.At(FGait::Dash,Sign>0?.375:.875,Arm-1).GetSafeNormal();
                const FQuat Drive=FQuat::FindBetweenNormals((Joints[Arm+1]-Joints[Arm]).GetSafeNormal(),Direction);
                SprintPose[Arm]=FTransform(Drive,Pivot-Drive.RotateVector(Joints[Arm]));
                SprintPose[Arm+1]=SprintPose[Arm];
            }
            Deform(Runner,Coat,SprintPose,Lane->Time,Lane->Tune.Gravity);
            V Still[2]={V::ZeroVector,V::ZeroVector},Moving[2]={V::ZeroVector,V::ZeroVector};
            int Count[2]{},FreeSleeve=0;
            double SleeveError=0.;
            double CapHeight=0.,RearRise=0.;
            int RearCount=0;
            for(int i=0;i<Coat.P.Num();++i) {
                const V X=Coat.P[i];
                const int Side=X.Y>0.;
                if(FMath::Abs(X.Y)>Joints[7].Y&&X.Z<.84) {
                    CapHeight=FMath::Max(CapHeight,X.Z-Joints[7].Z);
                    if(Side==(Sign>0)&&X.X<0.&&X.Z>Joints[7].Z-SleeveRadius&&X.Z<=Joints[7].Z) {
                        const int Link=3+4*Side;
                        const V Offset=Runner.Deformed[i]-SprintPose[Link].TransformPosition(Joints[Link]);
                        RearRise=FMath::Max(RearRise,Offset|RibPose.RotateVector(Up));
                        ++RearCount;
                    }
                }
                if(FMath::Abs(X.Y)>Joints[7].Y&&X.Z>Joints[7].Z+.02&&X.Z<.84) {
                    Still[Side]+=Straight[i];
                    Moving[Side]+=Runner.Deformed[i];
                    ++Count[Side];
                    OK&=Runner.Normals[i].IsNormalized()&&
                        FMath::Abs(Runner.Normals[i]|Runner.ClothTangents[i].TangentX)<.001;
                }
                if(X.Z>.64&&X.Z<.74&&Coat.Bones[i].R==3+4*Side&&Coat.Weights[i].R==255) {
                    ++FreeSleeve;
                    SleeveError=FMath::Max(SleeveError,V::Dist(SprintPose[3+4*Side].TransformPosition(X),Runner.Deformed[i])*PedestrianHeight);
                }
            }
            if(!Count[0]||!Count[1]) {OK=false;continue;}
            const V A=Flat(Still[1]/Count[1]-Still[0]/Count[0]);
            const V B=Flat(Moving[1]/Count[1]-Moving[0]/Count[0]);
            const double Turn=FMath::Atan2((A^B).Z,A|B);
            UE_LOG(LogTemp,Display,TEXT("Street cap %d samples %d %d yaw %.4f lower %d error %.5f cm"),
                Sign,Count[0],Count[1],FMath::RadiansToDegrees(Turn),FreeSleeve,SleeveError);
            OK&=Sign*Turn>Sign*RibYaw&&Sign*Turn<Sign*LineYaw&&FreeSleeve>0&&SleeveError<.001;
            UE_LOG(LogTemp,Display,TEXT("Street sleeve rise %d rear %d height %.4f cap %.4f cm"),
                Sign,RearCount,RearRise*PedestrianHeight,CapHeight*PedestrianHeight);
            OK&=RearCount>0&&RearRise>0.&&RearRise<=CapHeight;
        }
        // An independent glance must turn the skull without towing the
        // padded shoulder beyond its stationary socket. Check the actual
        // jacket surface and the transition from the collar to the sleeve.
        for(auto& Joint:TestPose) Joint=FTransform::Identity;
        for(double Turn:{-.733,.733}) {
            TestPose[9]=WalkingHead(TestPose[0],FQuat(Up,Turn),0.,V::ZeroVector);
            Deform(Runner,Coat,TestPose,Lane->Time,Lane->Tune.Gravity);
            double Yoke[2]{},SkullError=0.;
            int Count[2]{},Crown=0,Folds=0;
            for(int i=0;i<Straight.Num();++i) {
                const V X=Coat.P[i];
                if(FMath::Abs(X.Y)>Joints[7].Y&&X.Z>Joints[7].Z+.02&&X.Z<.84) {
                    const int Side=X.Y>0.;
                    Yoke[Side]+=V::Dist(Straight[i],Runner.Deformed[i])*PedestrianHeight;
                    ++Count[Side];
                    OK&=Runner.Normals[i].IsNormalized()&&
                        FMath::Abs(Runner.Normals[i]|Runner.ClothTangents[i].TangentX)<.001;
                }
                if(X.Z>.91&&X.X<0.&&Coat.Bones[i].R==9&&Coat.Weights[i].R==255) {
                    SkullError=FMath::Max(SkullError,V::Dist(TestPose[9].TransformPosition(X),Runner.Deformed[i])*PedestrianHeight);
                    ++Crown;
                }
            }
            for(int i=0;i<Coat.Index.Num();i+=3) {
                const int A=Coat.Index[i],B=Coat.Index[i+1],C=Coat.Index[i+2];
                const V X=Coat.P[A];
                if(X.Z<.78||X.Z>.84||FMath::Abs(X.Y)<.08) continue;
                auto Face=[&](const TArray<V>& Mesh) {return (Mesh[B]-Mesh[A])^(Mesh[C]-Mesh[A]);};
                Folds+=(Face(Straight)|Face(Runner.Deformed))<0.;
            }
            for(int Side:{0,1}) Yoke[Side]/=FMath::Max(1,Count[Side]);
            UE_LOG(LogTemp,Display,TEXT("Street yoke %.3f samples %d %d drag %.3f %.3f cm skull %.5f folds %d"),
                Turn,Count[0],Count[1],Yoke[0],Yoke[1],SkullError,Folds);
            OK&=Count[0]>0&&Count[1]>0&&Yoke[0]<1.5&&Yoke[1]<1.5&&Crown>0&&SkullError<.001&&!Folds;
        }
    }
    // At push-off the runner looks sideways over a pitched chest.
    // Measure the eye line normal to the gaze ray. Real banking must
    // still tip the head just as it does when looking straight ahead.
    for(double ChestBank:{-.14,.0,.14}) {
        const FQuat Ribs=FQuat(Up,.45)*FQuat(V::ForwardVector,ChestBank)*FQuat(V::RightVector,.32);
        const FTransform RibFrame(Ribs,Joints[0]-Ribs.RotateVector(Joints[0]));
        const V Flex=(FQuat(V::RightVector,.18).RotateVector(Up)-Up)*(Joints[9].Z-Joints[3].Z);
        constexpr double NodAngle=-.068;
        auto EyeIncline=[](FQuat Attitude) {
            const V Horizon=(Up^Attitude.GetForwardVector()).GetSafeNormal();
            return FMath::Acos(FMath::Clamp(Attitude.GetRightVector()|Horizon,-1.,1.))*
                FMath::Sign(Attitude.GetRightVector().Z);
        };
        const double Straight=EyeIncline(Ribs*FQuat(V::RightVector,NodAngle));
        double TiltError=0.,GazeError=0.,BaseError=0.;
        for(double Turn:{-.733,.0,.733}) {
            const FQuat Look(Up,Turn);
            const FTransform Solved=WalkingHead(RibFrame,Look,NodAngle,Flex);
            TiltError=FMath::Max(TiltError,FMath::Abs(EyeIncline(Solved.GetRotation())-Straight));
            const V Sight=(Ribs*Look*FQuat(V::RightVector,NodAngle)).GetForwardVector();
            GazeError=FMath::Max(GazeError,V::Dist(Solved.GetRotation().GetForwardVector(),Sight));
            BaseError=FMath::Max(BaseError,PedestrianHeight*V::Dist(Solved.TransformPosition(Joints[9]),
                RibFrame.TransformPosition(Joints[9]+Flex)));
        }
        UE_LOG(LogTemp,Display,TEXT("Street eye bank %.2f added %.3f gaze %.7f joint %.6f cm"),
            FMath::RadiansToDegrees(Straight),FMath::RadiansToDegrees(TiltError),GazeError,BaseError);
        OK&=TiltError<.001&&GazeError<.000001&&BaseError<.0001;
    }
    // Replay the two running takes with the same lateral room for
    // the jacket. Clearing a sleeve cannot spend the wrist stroke.
    {
        static const FGait CuffTakes;
        double BendMiss=0.,LaneMiss=0.,ArcMiss=0.;
        int MovedArms=0;
        for(int ClipId:{FGait::Run,FGait::Dash}) for(int HandId:{3,7}) {
            const double OutSide=HandId==7?1.:-1.;
            const double UpperLength=V::Dist(Joints[HandId+1],Joints[HandId]);
            const double LowerLength=V::Dist(TipOf(HandId+1),Joints[HandId+1]);
            for(int KeyId=0;KeyId<FGait::Poses;++KeyId) {
                const double AtKey=double(KeyId)/FGait::Poses;
                const V UpperRay=CuffTakes.At(ClipId,AtKey,HandId-1).GetSafeNormal();
                const V ForeRay=CuffTakes.At(ClipId,AtKey,HandId).GetSafeNormal();
                const double Slot=FMath::Lerp(.142,.179,FMath::SmoothStep(.14,.79,-UpperRay.X));
                const double Offset=OutSide*FMath::Clamp((Slot-OutSide*(UpperRay.Y*UpperLength+Joints[HandId].Y))/UpperLength,.0,.38);
                V U=UpperRay,F=ForeRay;
                ClearSleeve(U,F,Offset,UpperLength,LowerLength);
                MovedArms+=Offset!=0.;
                OK&=U.IsNormalized()&&F.IsNormalized();
                LaneMiss=FMath::Max3(LaneMiss,FMath::Abs(U.Y-(UpperRay+V::RightVector*Offset).GetSafeNormal().Y),
                    FMath::Abs(F.Y-(ForeRay-V::RightVector*(Offset*.52)).GetSafeNormal().Y));
                BendMiss=FMath::Max(BendMiss,FMath::Abs((UpperRay|ForeRay)-(U|F)));
                const V StartRay=UpperRay*UpperLength+ForeRay*LowerLength;
                const V EndRay=U*UpperLength+F*LowerLength;
                ArcMiss=FMath::Max(ArcMiss,V::Dist(V(StartRay.X,0.,StartRay.Z).GetSafeNormal(),V(EndRay.X,0.,EndRay.Z).GetSafeNormal()));
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Sleeve stroke %d lane %.7f bend %.7f direction %.7f"),MovedArms,LaneMiss,BendMiss,ArcMiss);
        OK&=MovedArms>0&&LaneMiss<1.e-6&&BendMiss<1.e-6&&ArcMiss<1.e-6;
    }
    // At 190 cm/s the gait is the retimed Neutral_FR cycle alone.
    // Start the same level approach on both supports across the cycle.
    // Read the solved lines between joints, independent of world yaw.
    {
        static const FGait RoadTakes;
        TGuardValue<decltype(Lane->Tune.FleeSpeed)> PaceGuard(Lane->Tune.FleeSpeed,190.f/421.f);
        double HipMiss=0.,ChestMiss=0.,TiltMiss=0.,PeakYaw=0.,PeakDrop=0.;
        int FeetSeen=0;
        for(int SamplePose=0;SamplePose<16;++SamplePose) {
            FPedestrian Jogger;
            Jogger.Id=Runner.Id;
            Jogger.Body=Runner.Body;
            Jogger.Model=Runner.Model;
            Jogger.Last=LaneStart;
            Jogger.Body->SetWorldLocation(LaneStart);
            Jogger.Plants[0]=Jogger.Plants[1]=LaneStart-Up*88.;
            Jogger.Model->SetWorldLocationAndRotation(Jogger.Plants[0],Rot::ZeroRotator);
            Jogger.Bind.Init(FTransform::Identity,10);
            Jogger.Heading=Jogger.Route=V::ForwardVector;
            Jogger.Alarm=1.f;
            Jogger.Decision=1.f;
            Jogger.Danger=LaneStart-V::ForwardVector*600.;
            Jogger.Speed=190.f;
            Jogger.Cycle=float(SamplePose*(2.*PI/16.));
            Runner=MoveTemp(Jogger);
            Lane->Camera=LaneStart+V::ForwardVector*3000.;
            Lane->People(Dt);
            OK&=Runner.HasPose&&!Runner.Down&&FMath::Abs(Runner.WalkStep.Size2D()/Dt-190.)<.1;
            for(int b=0;b<2;++b) if(Runner.Soles[b].Support.Get()==Deck) FeetSeen|=1<<b;
            const double AtPhase=FMath::Frac(Runner.Cycle/(2.*PI));
            const V BeltAxis=(Runner.Bind[5].TransformPosition(Joints[5])-Runner.Bind[1].TransformPosition(Joints[1])).GetSafeNormal();
            const V RibAxis=Runner.Bind[0].TransformVector(V::RightVector);
            auto Heading=[](V Across){return FMath::Atan2(-Across.X,Across.Y);};
            const double BeltYaw=RoadTakes.At(FGait::Jog,AtPhase,10).X;
            const double BeltDrop=RoadTakes.At(FGait::Jog,AtPhase,11).Y;
            PeakYaw=FMath::Max(PeakYaw,FMath::Abs(BeltYaw));
            PeakDrop=FMath::Max(PeakDrop,FMath::Abs(BeltDrop));
            HipMiss=FMath::Max(HipMiss,FMath::Abs(Heading(BeltAxis)-BeltYaw));
            TiltMiss=FMath::Max(TiltMiss,FMath::Abs(FMath::Asin(BeltAxis.Z)-BeltDrop));
            ChestMiss=FMath::Max(ChestMiss,FMath::Abs(Heading(RibAxis)-RoadTakes.At(FGait::Jog,AtPhase,1).Z));
        }
        UE_LOG(LogTemp,Display,TEXT("Street jog axes feet %d peak %.3f tilt %.3f errors %.4f %.4f %.4f deg"),
            FeetSeen,FMath::RadiansToDegrees(PeakYaw),FMath::RadiansToDegrees(PeakDrop),FMath::RadiansToDegrees(HipMiss),
            FMath::RadiansToDegrees(TiltMiss),FMath::RadiansToDegrees(ChestMiss));
        OK&=FeetSeen==3&&PeakYaw>FMath::DegreesToRadians(3.)&&PeakDrop>FMath::DegreesToRadians(1.)&&
            FMath::Max3(HipMiss,TiltMiss,ChestMiss)<FMath::DegreesToRadians(.1);
    }
    // Present the threat to each side of the same captured sprint pose.
    // The head still turns when the stride supplies the entire glance.
    {
        auto* NearWatcher=Component<USphereComponent>();
        NearWatcher->SetSphereRadius(88.f);
        NearWatcher->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        TGuardValue<USphereComponent*> TestHunter(Lane->Player.Body,NearWatcher);
        for(double SightPhase:{.27,.77}) {
            auto GlanceRig=[&](double GazeSide) {
                FPedestrian LookRunner;
                LookRunner.Id=Runner.Id;
                LookRunner.Body=Runner.Body;
                LookRunner.Model=Runner.Model;
                LookRunner.Last=LaneStart;
                LookRunner.Body->SetWorldLocation(LaneStart);
                LookRunner.Plants[0]=LookRunner.Plants[1]=LaneStart-Up*88.;
                LookRunner.Model->SetWorldLocationAndRotation(LookRunner.Plants[0],Rot::ZeroRotator);
                LookRunner.Bind.Init(FTransform::Identity,10);
                LookRunner.Speed=421.f;
                LookRunner.Cycle=float(SightPhase*2.*PI);
                LookRunner.Alarm=1.f;
                LookRunner.Heading=LookRunner.Route=V::ForwardVector;
                LookRunner.Danger=LaneStart+(GazeSide!=0.?V::RightVector*(800.*GazeSide):-V::ForwardVector*1800.);
                NearWatcher->SetWorldLocation(LookRunner.Danger);
                LookRunner.Decision=1.f;
                Runner=MoveTemp(LookRunner);
                Lane->People(Dt);
                const V Across=Runner.Bind[7].TransformPosition(Joints[7])-Runner.Bind[3].TransformPosition(Joints[3]);
                return V(FMath::Atan2(-Across.X,Across.Y),Runner.Bind[9].Rotator().Yaw,Runner.Cycle);
            };
            const V StraightLook=GlanceRig(0.);
            const double RibSense=FMath::Sign(StraightLook.X);
            const V FaceLead=GlanceRig(RibSense),CrossLook=GlanceRig(-RibSense);
            UE_LOG(LogTemp,Display,TEXT("Street glance phase %.2f stride %.4f lead %.4f across %.4f eyes %.2f"),
                SightPhase,StraightLook.X,FaceLead.X,CrossLook.X,FaceLead.Y);
            OK&=FMath::Abs(StraightLook.X)>.135&&FMath::Abs(FaceLead.X-StraightLook.X)<.001&&
                RibSense*FaceLead.Y>20.&&RibSense*(StraightLook.X-CrossLook.X)>.10&&
                StraightLook.Z==FaceLead.Z&&StraightLook.Z==CrossLook.Z;
        }
        // Both animals can be nearby on opposite sides of a shop.
        // Screen the nearer one, then put both behind the same wall.
        auto* SecondWatcher=Component<USphereComponent>();
        SecondWatcher->SetSphereRadius(88.f);
        SecondWatcher->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        auto* SecondHide=Component<Skin>();
        SecondHide->SetVisibility(true);
        TGuardValue<USphereComponent*> RivalBodyGuard(Lane->Rival.Body,SecondWatcher);
        TGuardValue<Skin*> RivalViewGuard(Lane->Rival.Hide,SecondHide);
        TGuardValue<bool> TwoThreats(Lane->Won,false);
        auto* HunterWall=PrepareShape(TEXT("Cube"),TEXT("cement"),LaneStart+V(0.,202.,0.),
            V(280.,20.,230.),Rot::ZeroRotator);
        Solid(HunterWall,false);
        const V NearHunter=LaneStart+V(0.,410.,0.);
        for(bool RivalFirst:{false,true}) for(bool Sheltered:{false,true}) for(int ThreatMask:{0,1,2}) {
            const V FarHunter=LaneStart+V(0.,ThreatMask==2?720.:-720.,0.);
            NearWatcher->SetWorldLocation(RivalFirst?FarHunter:NearHunter);
            SecondWatcher->SetWorldLocation(RivalFirst?NearHunter:FarHunter);
            HunterWall->SetCollisionEnabled(ThreatMask?ECollisionEnabled::QueryAndPhysics:ECollisionEnabled::NoCollision);
            FPedestrian CrossLooker;
            CrossLooker.Id=Runner.Id;
            CrossLooker.Body=Runner.Body;
            CrossLooker.Model=Runner.Model;
            CrossLooker.Last=LaneStart;
            CrossLooker.Body->SetWorldLocation(LaneStart);
            CrossLooker.Plants[0]=CrossLooker.Plants[1]=LaneStart-Up*88.;
            CrossLooker.Model->SetWorldLocationAndRotation(CrossLooker.Plants[0],Rot::ZeroRotator);
            CrossLooker.Bind.Init(FTransform::Identity,10);
            CrossLooker.Heading=V::ForwardVector;
            CrossLooker.Hiding=Sheltered;
            CrossLooker.Alarm=Sheltered?.7f:0.f;
            CrossLooker.Decision=1.f;
            Runner=MoveTemp(CrossLooker);
            Lane->People(Dt);
            const V ExpectedSight=ThreatMask==2?V::ZeroVector:ThreatMask==1?FarHunter:NearHunter;
            UE_LOG(LogTemp,Display,TEXT("Street second sight rival near %d sheltered %d walls %d alarm %.3f hiding %d error %.2f"),
                int(RivalFirst),int(Sheltered),ThreatMask,Runner.Alarm,int(Runner.Hiding),V::Dist(ExpectedSight,Runner.Danger));
            OK&=Runner.Danger.Equals(ExpectedSight,.01)&&Runner.Hiding==(Sheltered&&ThreatMask==2)&&
                (Runner.Alarm>0.f)==(Sheltered||ThreatMask!=2);
        }
        HunterWall->DestroyComponent();
        SecondHide->DestroyComponent();
        SecondWatcher->DestroyComponent();
        NearWatcher->DestroyComponent();
    }
    // Make the same cut to either side during the first loaded
    // stance. Measure the ribs in the new hip frame,
    // subtracting the matched straight stride at the same speed.
    double PriorCarry[2]{};
    for(int ArcHz:{24,120}) {
        const float ArcDt=1.f/ArcHz;
        auto BendRun=[&](int Sign) {
            FPedestrian Sprinter;
            Sprinter.Id=Runner.Id;
            Sprinter.Body=Runner.Body;
            Sprinter.Model=Runner.Model;
            Sprinter.Last=LaneStart;
            Sprinter.Body->SetWorldLocation(LaneStart);
            Sprinter.Plants[0]=Sprinter.Plants[1]=LaneStart-Up*88.;
            Sprinter.Model->SetWorldLocationAndRotation(Sprinter.Plants[0],Rot::ZeroRotator);
            Sprinter.Bind.Init(FTransform::Identity,10);
            Sprinter.Speed=421.f;
            Sprinter.Cycle=float(.04*2.*PI);
            Sprinter.Alarm=1.f;
            Sprinter.Heading=Sprinter.Route=V::ForwardVector;
            Sprinter.Danger=LaneStart-V::ForwardVector*600.;
            Sprinter.Decision=1.f;
            Runner=MoveTemp(Sprinter);
            Lane->Camera=LaneStart+V::ForwardVector*3000.;
            Lane->People(ArcDt);
            const V FixedPrint=Runner.Plants[0];
            for(int ArcStep=1;ArcStep<=ArcHz/12;++ArcStep) {
                OK&=Runner.Soles[0].Support.Get()==Deck;
                Runner.Route=Rot(0.,Sign*96.*ArcStep*ArcDt,0.).Vector();
                Lane->People(ArcDt);
                // Rebuild the rolled ankle from the original fixed print.
                const auto Rock=LoadScan(Runner.Id)[0].AnkleLift(0,Runner.FootPitch[0]);
                const V AtBoot=FixedPrint+(Rot(0,Runner.FootYaw[0],0).Vector()*Rock.X+Up*Rock.Y)*PedestrianHeight;
                const V AtJoint=Runner.Model->GetComponentTransform().TransformPosition(
                    Runner.Bind[2].TransformPosition(TipOf(2)));
                OK&=Runner.Soles[0].Support.Get()==Deck&&AtJoint.Equals(AtBoot,.01);
            }
            const V RibLine=Runner.Bind[0].TransformVector(V::RightVector);
            const V HipLine=Runner.Bind[5].TransformPosition(Joints[5])-Runner.Bind[1].TransformPosition(Joints[1]);
            return V(FMath::RadiansToDegrees(FMath::Atan2(-RibLine.X,RibLine.Y)),
                FMath::RadiansToDegrees(FMath::Atan2(-HipLine.X,HipLine.Y)),Runner.Model->GetComponentRotation().Yaw);
        };
        const V Forward=BendRun(0);
        for(int Sign:{-1,1}) {
            const V Arc=BendRun(Sign);
            const double Carry=Sign*FMath::FindDeltaAngleDegrees(Arc.X,Forward.X);
            const double Steered=Sign*FMath::FindDeltaAngleDegrees(Forward.Z,Arc.Z);
            const double HipError=FMath::Abs(FMath::FindDeltaAngleDegrees(Forward.Y,Arc.Y));
            UE_LOG(LogTemp,Display,TEXT("Street steering %d Hz side %d heading %.4f hip %.5f ribs %.4f"),
                ArcHz,Sign,Steered,HipError,Carry);
            OK&=Steered>7.9&&HipError<.05&&Carry>.35&&Carry<Steered&&
                (ArcHz==24||FMath::Abs(Carry-PriorCarry[int(Sign>0)])<.2);
            PriorCarry[int(Sign>0)]=Carry;
        }
    }
    // Enter the cut in flight. Compare the last loaded hip and first
    // free rise with the same step taken straight across this deck.
    for(int LeadSole:{0,1}) for(int RollHz:{24,60,120}) {
        const float RollDt=1.f/RollHz;
        const auto& OutsoleScan=LoadScan(Runner.Id)[0];
        static const FGait StepClock;
        const double StepPeriod=FMath::Lerp(StepClock.At(FGait::Run,0.,10).Y,StepClock.At(FGait::Dash,0.,10).Y,
            FMath::SmoothStep(381.,608.,421.));
        auto DepartDeck=[&](double Bearing) {
            FPedestrian Cutter;
            Cutter.Id=Runner.Id;
            Cutter.Body=Runner.Body;
            Cutter.Model=Runner.Model;
            Cutter.Last=LaneStart;
            Cutter.Body->SetWorldLocation(LaneStart);
            Cutter.Plants[0]=Cutter.Plants[1]=LaneStart-Up*88.;
            Cutter.Model->SetWorldLocationAndRotation(Cutter.Plants[0],Rot::ZeroRotator);
            Cutter.Bind.Init(FTransform::Identity,10);
            Cutter.Speed=421.f;
            Cutter.Cycle=float((1.006+.5*LeadSole-2.*RollDt/StepPeriod)*2.*PI);
            Cutter.Heading=Cutter.Route=V::ForwardVector;
            Cutter.Alarm=Cutter.Decision=1.f;
            Cutter.Danger=LaneStart-V::ForwardVector*600.;
            Runner=MoveTemp(Cutter);
            Lane->People(RollDt);
            OK&=!Runner.Soles[0].Support.IsValid()&&!Runner.Soles[1].Support.IsValid();
            Runner.Route=Rot(0.,Bearing,0.).Vector();
            V InitialPrint=V::ZeroVector;
            double HeldZ=0.,ToeAngle=0.;
            for(int TickOnDeck=0;TickOnDeck<RollHz/3;++TickOnDeck) {
                const double OldPitch=Runner.FootPitch[LeadSole];
                Lane->People(RollDt);
                const auto& RootFrame=Runner.Model->GetComponentTransform();
                const double Pelvis=RootFrame.TransformPosition(Runner.Bind[0].TransformPosition(Joints[0])).Z;
                OK&=!Runner.Soles[1-LeadSole].Support.IsValid();
                if(!Runner.Soles[LeadSole].Support.IsValid()) {
                    OK&=TickOnDeck>=3&&ToeAngle>0.&&(Bearing==0.?FMath::Abs(Runner.Heading.Y)<.001:
                        FMath::Sign(Bearing)*Runner.Heading.Y>.2);
                    return V(HeldZ-LaneStart.Z+88.,Pelvis-HeldZ,ToeAngle);
                }
                if(!TickOnDeck) InitialPrint=Runner.Plants[LeadSole];
                ToeAngle=Runner.FootPitch[LeadSole];
                const auto Rock=OutsoleScan.AnkleLift(LeadSole,ToeAngle);
                const V BootAxis=Rot(0.,Runner.FootYaw[LeadSole],0.).Vector();
                const V Grounded=InitialPrint+PedestrianHeight*(BootAxis*Rock.X+Up*Rock.Y);
                const int Shin=2+LeadSole*4;
                const V JointPoint=RootFrame.TransformPosition(Runner.Bind[Shin].TransformPosition(TipOf(Shin)));
                OK&=Runner.Soles[LeadSole].Support.Get()==Deck&&Grounded.Equals(JointPoint,.01)&&
                    FMath::Abs(ToeAngle-OldPitch)<=16.*RollDt+1.e-6;
                HeldZ=Pelvis;
            }
            OK=false;
            return V::ZeroVector;
        };
        const V LevelStep=DepartDeck(0.);
        const V BankStep=DepartDeck(LeadSole?-24.:24.);
        UE_LOG(LogTemp,Display,TEXT("Street toe drive %d Hz side %d hip %.3f %.3f rise %.3f %.3f roll %.4f %.4f"),
            RollHz,LeadSole,LevelStep.X,BankStep.X,LevelStep.Y,BankStep.Y,LevelStep.Z,BankStep.Z);
        // Allow the straight knee's own fitting margin. A level turn
        // should not spend a new extension when neither toe can push.
        OK&=LevelStep.Y>0.&&BankStep.Y>0.&&BankStep.Y<=LevelStep.Y+.002*PedestrianHeight&&
            BankStep.X>=LevelStep.X-.002*PedestrianHeight;
    }
    // Change course at the same instant in flight. Compare the free
    // ankle against the straight take before the next shoe can steer
    // the body. Less time must give less lateral reach, on either leg.
    for(int OutsideBoot:{0,1}) {
        const double CutSide=OutsideBoot?1.:-1.;
        double FirstSpread=0.,LastSpread=0.;
        for(int CutHz:{24,60,120}) {
            double ViewPitch[2]{},RibPitch[2]{};
            auto FreeAnkle=[&](double CourseYaw) {
                FPedestrian AirRunner;
                AirRunner.Id=Runner.Id;
                AirRunner.Body=Runner.Body;
                AirRunner.Model=Runner.Model;
                AirRunner.Last=LaneStart;
                AirRunner.Body->SetWorldLocation(LaneStart);
                AirRunner.Plants[0]=AirRunner.Plants[1]=LaneStart-Up*88.;
                AirRunner.Model->SetWorldLocationAndRotation(AirRunner.Plants[0],Rot::ZeroRotator);
                AirRunner.Bind.Init(FTransform::Identity,10);
                AirRunner.Speed=421.f;
                AirRunner.Cycle=float((.40+.50*OutsideBoot)*2.*PI);
                AirRunner.Alarm=1.f;
                AirRunner.Heading=AirRunner.Route=V::ForwardVector;
                AirRunner.Danger=LaneStart-V::ForwardVector*600.;
                AirRunner.Decision=1.f;
                Runner=MoveTemp(AirRunner);
                Lane->People(Dt);
                OK&=Runner.HasPose&&!Runner.Soles[0].Support.IsValid()&&!Runner.Soles[1].Support.IsValid();
                Runner.Route=Rot(0.,CourseYaw,0.).Vector();
                Lane->People(1.f/CutHz);
                OK&=Runner.Heading.Equals(V::ForwardVector,.0001)&&!Runner.Soles[OutsideBoot].Support.IsValid();
                // Both takes are still in flight. Isolate the head response
                // to the requested brake from the motion of the stride.
                const int TiltTake=CourseYaw!=0.;
                RibPitch[TiltTake]=Runner.Bind[0].Rotator().Pitch;
                ViewPitch[TiltTake]=Runner.Bind[9].Rotator().Pitch;
                const int ShinIndex=2+4*OutsideBoot;
                return Runner.Bind[ShinIndex].TransformPosition(TipOf(ShinIndex)).Y*PedestrianHeight;
            };
            const double StraightBoot=FreeAnkle(0.);
            const double SpreadCm=CutSide*(FreeAnkle(-CutSide*39.)-StraightBoot);
            const double RibStep=FMath::FindDeltaAngleDegrees(RibPitch[0],RibPitch[1]);
            const double EyeStep=FMath::FindDeltaAngleDegrees(ViewPitch[0],ViewPitch[1]);
            UE_LOG(LogTemp,Display,TEXT("Street free gaze %d Hz side %d ribs %.4f eyes %.4f deg"),
                CutHz,OutsideBoot,RibStep,EyeStep);
            // The neck counteracts the chest. It must not turn a small
            // change in the ribs into a larger nod the other way.
            OK&=FMath::Abs(RibStep)>.01&&FMath::Abs(EyeStep)<FMath::Abs(RibStep);
            UE_LOG(LogTemp,Display,TEXT("Street free ankle %d Hz side %d initial spread %.4f cm"),CutHz,OutsideBoot,SpreadCm);
            if(CutHz==24) FirstSpread=SpreadCm;
            OK&=SpreadCm>0.&&(CutHz==24||SpreadCm<LastSpread)&&(CutHz!=120||2.*SpreadCm<FirstSpread);
            LastSpread=SpreadCm;
        }
    }
    // Measure the loaded turning start on each foot. An accelerating
    // runner tips farther than the take. The outside upper arm should
    // keep the recorded angle to the spine and carry the wrist with it.
    for(int LeadBoot:{0,1}) {
        FPedestrian Start;
        Start.Id=Runner.Id;
        Start.Body=Runner.Body;
        Start.Model=Runner.Model;
        Start.Body->SetWorldLocation(LaneStart);
        Start.Last=LaneStart;
        Start.Plants[0]=Start.Plants[1]=LaneStart-Up*88.;
        Start.Model->SetWorldLocationAndRotation(Start.Plants[0],Rot::ZeroRotator);
        Start.Bind.Init(FTransform::Identity,10);
        Start.Heading=Start.Route=V::ForwardVector;
        Start.Alarm=1.f;
        Start.Decision=1.f;
        Start.Danger=LaneStart-V::ForwardVector*600.;
        Start.Speed=150.f;
        Start.TurningStart=true;
        Start.FirstStep=LeadBoot;
        Start.Cycle=(LeadBoot+.46)*PI;
        Runner=MoveTemp(Start);
        Lane->Camera=LaneStart+V::ForwardVector*3000.;
        Lane->People(Dt);
        static const FGait Take;
        const double Phase=(Runner.Cycle/PI-LeadBoot)*.5;
        auto Captured=[&](int Track) {return Take.FromRest(Phase,Track,LeadBoot!=0,true);};
        const V Angles=Captured(1);
        const V Original=(FQuat(Up,Angles.Z)*FQuat(V::ForwardVector,Angles.X)*FQuat(V::RightVector,Angles.Y)).RotateVector(Up);
        const V Spine=Runner.Bind[0].TransformVector(Up);
        const int Arm=LeadBoot?3:7;
        const V Socket=Runner.Bind[Arm].TransformPosition(Joints[Arm]);
        const V Elbow=Runner.Bind[Arm+1].TransformPosition(Joints[Arm+1]);
        const V Wrist=Runner.Bind[Arm+1].TransformPosition(TipOf(Arm+1));
        const V Upper=(Elbow-Socket).GetSafeNormal(),Fore=(Wrist-Elbow).GetSafeNormal();
        const V SourceArm=Captured(Arm-1).GetSafeNormal(),SourceFore=Captured(Arm).GetSafeNormal();
        const double AngleError=FMath::Abs((Upper|Spine)-(SourceArm|Original));
        const double BendError=FMath::Abs((Upper|Fore)-(SourceArm|SourceFore));
        const double Rise=(Upper.Z-SourceArm.Z)*(Joints[Arm+1]-Joints[Arm]).Size()*PedestrianHeight;
        UE_LOG(LogTemp,Display,TEXT("Street drive boot %d phase %.3f loaded %d rise %.3f cm rib %.5f bend %.5f"),
            LeadBoot,Phase,int(Runner.Soles[LeadBoot].Support.Get()==Deck),Rise,AngleError,BendError);
        OK&=Runner.HasPose&&Runner.TurningStart&&Phase>.25&&Phase<.5&&Runner.Soles[LeadBoot].Support.Get()==Deck&&
            Rise>1.5&&AngleError<.005&&BendError<.005;
    }
    // Same speed, rig and heel phase. A long step permits a longer
    // rear wrist arc. The front hand and the planted boot stay on the take.
    {
        auto CadenceLane=MakeUnique<FStreet>(Pawn);
        CadenceLane->Player.Body=Player.Body;
        CadenceLane->Won=true;
        CadenceLane->Camera=LaneStart+V::ForwardVector*3000.;
        CadenceLane->Lens=Rot::ZeroRotator;
        CadenceLane->Crowd.SetNum(36);
        for(auto& Waiting:CadenceLane->Crowd) Waiting.Escaped=true;
        static const FGait ReachTake;
        const double SprintMix=FMath::SmoothStep(381.,608.,421.);
        const double Nominal=FMath::Lerp(ReachTake.At(FGait::Run,0.,10).Y,ReachTake.At(FGait::Dash,0.,10).Y,SprintMix);
        for(int PaceId:{0,10,35}) for(int Sock:{0,1}) for(int RateHz:{24,60,120}) {
            const float FrameDt=1.f/RateHz;
            const double Factor=1.+.073*FMath::Sin(2.4*PaceId);
            const double Key=.20+.5*Sock;
            auto& GaitRunner=CadenceLane->Crowd[PaceId];
            GaitRunner=FPedestrian{};
            GaitRunner.Id=Runner.Id;
            GaitRunner.Body=Runner.Body;
            GaitRunner.Model=Runner.Model;
            GaitRunner.Body->SetWorldLocation(LaneStart);
            GaitRunner.Last=LaneStart;
            GaitRunner.Plants[0]=GaitRunner.Plants[1]=LaneStart-Up*88.;
            GaitRunner.Model->SetWorldLocationAndRotation(GaitRunner.Plants[0],Rot::ZeroRotator);
            GaitRunner.Bind.Init(FTransform::Identity,10);
            GaitRunner.Heading=GaitRunner.Route=V::ForwardVector;
            GaitRunner.Speed=421.f;
            GaitRunner.Alarm=GaitRunner.Decision=1.f;
            GaitRunner.Danger=LaneStart-V::ForwardVector*600.;
            GaitRunner.Cycle=float((Key-2.*Factor*FrameDt/Nominal)*2.*PI);
            CadenceLane->People(FrameDt);
            const V InitialPrint=GaitRunner.Plants[Sock];
            OK&=GaitRunner.Soles[Sock].Support.Get()==Deck;
            CadenceLane->People(FrameDt);
            const double UsedPhase=GaitRunner.Cycle/(2.*PI);
            OK&=FMath::Abs(UsedPhase-Key)<1.e-5&&FMath::Abs(GaitRunner.WalkStep.Size2D()/FrameDt-421.)<.01&&
                GaitRunner.Soles[Sock].Support.Get()==Deck&&!GaitRunner.Soles[1-Sock].Support.IsValid()&&
                InitialPrint.Equals(GaitRunner.Plants[Sock],.01)&&!GaitRunner.Falling&&GaitRunner.Stumble==0.;
            const double Carriage=FMath::Cos(1.71*PaceId);
            const double Weight=FMath::Lerp(SprintMix,1.,.4+.32*Carriage);
            auto Captured=[&](int Track) {
                return FMath::Lerp(ReachTake.At(FGait::Run,UsedPhase,Track),
                    ReachTake.At(FGait::Dash,UsedPhase,Track),Weight).GetSafeNormal();
            };
            for(int ArmSide:{0,1}) {
                const int ArmLink=3+4*ArmSide;
                const V Lift=Captured(ArmLink-1),Reach=Captured(ArmLink);
                const double A=V::Dist(Joints[ArmLink],Joints[ArmLink+1]);
                const double B=V::Dist(Joints[ArmLink+1],TipOf(ArmLink+1));
                auto SpanAt=[&](double Release) {
                    return (Lift*A+FQuat((Lift^Reach).GetSafeNormal(),-Release).RotateVector(Reach)*B).Size()*PedestrianHeight;
                };
                const bool Back=ArmSide!=Sock;
                const double Before=SpanAt(Back?.17*(1.-Carriage):0.);
                const double Target=Back?FMath::Clamp(Before/Factor,SpanAt(0.),SpanAt(.34)):Before;
                const V Socket=GaitRunner.Bind[ArmLink].TransformPosition(Joints[ArmLink]);
                const V Elbow=GaitRunner.Bind[ArmLink+1].TransformPosition(Joints[ArmLink+1]);
                const V Wrist=GaitRunner.Bind[ArmLink+1].TransformPosition(TipOf(ArmLink+1));
                const double Delivered=V::Dist(Socket,Wrist)*PedestrianHeight;
                if(Back) UE_LOG(LogTemp,Display,TEXT("Street free elbow id %d boot %d Hz %d phase %.5f base %.3f target %.3f delivered %.3f cm"),
                    PaceId,Sock,RateHz,UsedPhase,Before,Target,Delivered);
                OK&=FMath::Abs(Delivered-Target)<.01&&FMath::Abs(V::Dist(Socket,Elbow)-A)<1.e-5&&
                    FMath::Abs(V::Dist(Elbow,Wrist)-B)<1.e-5;
                if(Back&&PaceId) OK&=PaceId==10?Target>Before+1.:Target<Before-1.;
            }
            GaitRunner.Escaped=true;
        }
    }
    // The alarm is behind the runner. Compare the free sightline
    // with the independent +Z skull axis of the two start captures.
    for(int NodHz:{24,60,120}) for(bool TurnOut:{false,true}) for(int PushSide:{0,1}) {
        FPedestrian DrivePose;
        DrivePose.Id=Runner.Id;
        DrivePose.Body=Runner.Body;
        DrivePose.Model=Runner.Model;
        DrivePose.Body->SetWorldLocation(LaneStart);
        DrivePose.Last=LaneStart;
        DrivePose.Plants[0]=DrivePose.Plants[1]=LaneStart-Up*88.;
        DrivePose.Model->SetWorldLocationAndRotation(DrivePose.Plants[0],Rot::ZeroRotator);
        DrivePose.Bind.Init(FTransform::Identity,10);
        DrivePose.Heading=DrivePose.Route=V::ForwardVector;
        DrivePose.Alarm=1.f;
        DrivePose.Decision=1.f;
        DrivePose.Danger=LaneStart-V::ForwardVector*600.;
        DrivePose.Speed=150.f;
        DrivePose.TurningStart=TurnOut;
        DrivePose.FirstStep=PushSide;
        DrivePose.Cycle=(PushSide+.46)*PI;
        Runner=MoveTemp(DrivePose);
        Lane->People(1.f/NodHz);
        const double NodPhase=(Runner.Cycle/PI-PushSide)*.5;
        // Stride 26beb5d, heel-clock rows 12 and 16. The intermediate
        // samples lie within 0.03 degrees of their chord.
        const double Taken=TurnOut?FMath::Lerp(1.3257,2.7190,(NodPhase-.25)*12.):
            FMath::Lerp(2.2011,2.1582,(NodPhase-.25)*12.);
        const auto RibAim=Runner.Bind[0].GetRotation();
        const auto FreeAim=RibAim*FQuat(Up,FMath::DegreesToRadians(-RibAim.Rotator().Yaw));
        const double Limit=-(FreeAim*FQuat(V::RightVector,-.32)).Rotator().Pitch;
        const double ReadPitch=-Runner.Bind[9].Rotator().Pitch;
        UE_LOG(LogTemp,Display,TEXT("Drive gaze %d Hz turn %d side %d phase %.4f eyes %.3f take %.3f limit %.3f"),
            NodHz,int(TurnOut),PushSide,NodPhase,ReadPitch,Taken,Limit);
        OK&=Runner.HasPose&&Runner.TurningStart==TurnOut&&NodPhase>.23&&NodPhase<.36&&
            Runner.Soles[PushSide].Support.Get()==Deck&&FMath::Abs(ReadPitch-FMath::Max(Taken,Limit))<.25;
    }
    // On the same tread compare the same descending stride with and
    // without downward momentum. The grade still to come down is
    // measured at the pelvis, after clearance of the upper kerb.
    for(int CatchBoot:{0,1}) {
        struct FCatchRead {double Hip,Ribs,Collar; V Heel; bool Held; double Lever,ShoulderZ,Across;};
        auto CatchPose=[&](double GradeCm,double DownSpeed,bool InAir,TArray<FCatchRead>* Path=nullptr) {
            FPedestrian CatchRunner;
            CatchRunner.Id=Runner.Id;
            CatchRunner.Body=Runner.Body;
            CatchRunner.Model=Runner.Model;
            CatchRunner.Body->SetWorldLocation(LaneStart);
            CatchRunner.Last=LaneStart;
            CatchRunner.Plants[0]=CatchRunner.Plants[1]=LaneStart-Up*88.;
            CatchRunner.Model->SetWorldLocationAndRotation(CatchRunner.Plants[0],Rot::ZeroRotator);
            CatchRunner.Bind.Init(FTransform::Identity,10);
            CatchRunner.Heading=CatchRunner.Route=V::ForwardVector;
            CatchRunner.Alarm=1.f;
            CatchRunner.Speed=421.f;
            CatchRunner.Decision=1.f;
            CatchRunner.Danger=LaneStart-V::ForwardVector*600.;
            CatchRunner.Cycle=((InAir?.805:.915)-.5*CatchBoot)*(2.*PI);
            Runner=MoveTemp(CatchRunner);
            // Fit the airborne pose first. Keep horizontal motion and
            // the take unchanged when setting the incoming hip speed.
            Lane->People(Dt);
            OK&=Runner.HasPose&&!Runner.Soles[0].Support.IsValid()&&!Runner.Soles[1].Support.IsValid();
            Runner.Model->AddWorldOffset(Up*GradeCm);
            Runner.JointSpeed[0].Z=-DownSpeed;
            Lane->People(Dt);
            const auto& Posed=Runner.Bind;
            const V Hip=Posed[0].TransformPosition(Joints[0]);
            const V Left=Posed[3].TransformPosition(Joints[3]),Right=Posed[7].TransformPosition(Joints[7]);
            const V Line=Right-Left;
            OK&=Runner.HasPose&&!Runner.Down&&!Runner.Soles[1-CatchBoot].Support.IsValid()&&
                (InAir?!Runner.Soles[CatchBoot].Support.IsValid():Runner.Soles[CatchBoot].Support.Get()==Deck);
            const double ShoulderLead=(((Left+Right)*.5-Hip)|V::ForwardVector)*PedestrianHeight;
            const V Result(ShoulderLead,FMath::Atan2(-Line.X,Line.Y),Runner.Plants[CatchBoot].Z);
            if(Path) for(int i=0;i<8;++i) {
                if(i) Lane->People(Dt);
                const FTransform& WorldPose=Runner.Model->GetComponentTransform();
                auto JointAt=[&](int j,V Point) {return WorldPose.TransformPosition(Runner.Bind[j].TransformPosition(Point));};
                const int Shin=2+CatchBoot*4;
                const bool OnDeck=Runner.Soles[CatchBoot].Support.Get()==Deck;
                const V Chest=(JointAt(3,Joints[3])+JointAt(7,Joints[7]))*.5;
                Path->Add({JointAt(0,Joints[0]).Z,Chest.Z,V::Dist(JointAt(9,Joints[9]),JointAt(0,Joints[9])),
                    JointAt(Shin,TipOf(Shin)),OnDeck,
                    (Runner.Plants[CatchBoot]-JointAt(0,Joints[0]))|WorldPose.GetUnitAxis(EAxis::Y),
                    JointAt(7,Joints[7]).Z-JointAt(3,Joints[3]).Z,
                    (JointAt(7,Joints[7])-JointAt(3,Joints[3]))|WorldPose.GetUnitAxis(EAxis::Y)});
                if(!OnDeck) break;
            }
            return Result;
        };
        const V Still=CatchPose(4.5,0.,false);
        const V Loaded=CatchPose(4.5,96.,false);
        const V Level=CatchPose(0.,96.,false)-CatchPose(0.,0.,false);
        const V Flight=CatchPose(4.5,96.,true)-CatchPose(4.5,0.,true);
        const V Rising=CatchPose(4.5,-96.,false);
        UE_LOG(LogTemp,Display,TEXT("Street catch boot %d lead %.4f cm turn %.6f anchor %.5f level %.5f free %.5f rise %.5f"),
            CatchBoot,Loaded.X-Still.X,Loaded.Y-Still.Y,Loaded.Z-Still.Z,Level.Size(),Flight.Size(),V::Dist(Rising,Still));
        OK&=Loaded.X-Still.X>.35&&Loaded.X-Still.X<3.&&FMath::Abs(Loaded.Y-Still.Y)<.003&&
            FMath::Abs(Loaded.Z-Still.Z)<.001&&Level.IsNearlyZero(.001)&&Flight.IsNearlyZero(.001)&&
            Rising.Equals(Still,.001);
        // Same take, tread and shoe. Compare the actual solved joints
        // through compression and the return to flight, including seams.
        TArray<FCatchRead> SoftDrop,HardDrop;
        CatchPose(4.5,0.,false,&SoftDrop);
        CatchPose(4.5,96.,false,&HardDrop);
        const int Samples=FMath::Min(SoftDrop.Num(),HardDrop.Num());
        double HipDip=0.,RibDip=0.,HeelShift=0.,CollarShift=0.;
        for(int i=0;i<Samples;++i) {
            const auto& A=SoftDrop[i];const auto& B=HardDrop[i];
            OK&=A.Held==B.Held;
            if(!B.Held) break;
            HipDip=FMath::Max(HipDip,A.Hip-B.Hip);
            RibDip=FMath::Max(RibDip,A.Ribs-B.Ribs);
            HeelShift=FMath::Max(HeelShift,V::Dist(A.Heel,B.Heel));
            CollarShift=FMath::Max(CollarShift,FMath::Abs(A.Collar-B.Collar));
        }
        // Compare both sockets during the deepest part of the catch.
        // An off-centre vertical reaction lifts the shoulder over the
        // working shoe relative to the opposite one.
        for(int i=0;i<Samples;++i) {
            const auto& A=SoftDrop[i];const auto& B=HardDrop[i];
            if(!B.Held||A.Hip-B.Hip<HipDip-.001) continue;
            const double Transfer=(B.ShoulderZ-A.ShoulderZ)*FMath::Sign(B.Lever);
            UE_LOG(LogTemp,Display,TEXT("Street load boot %d lever %.4f cm dip %.4f shoulder %.4f"),CatchBoot,B.Lever,HipDip,Transfer);
            OK&=FMath::Abs(B.Lever)>.5&&Transfer>.05&&Transfer<HipDip;
            // The heel stroke is already a displacement. Check the two
            // shoulder sockets at peak knee travel, before the shoe lifts.
            const double HalfSpine=.5*PedestrianHeight*V::Dist(Joints[0],TipOf(0));
            const double Deflect=.75*HipDip*FMath::Abs(B.Lever)/FMath::Square(HalfSpine);
            const double ExpectedRise=A.Across*FMath::Sin(Deflect);
            UE_LOG(LogTemp,Display,TEXT("Curb shoulder boot %d loaded %.4f expected %.4f cm"),CatchBoot,Transfer,ExpectedRise);
            OK&=ExpectedRise>.1&&FMath::Abs(Transfer-ExpectedRise)<.05;
        }
        const double ReleaseGap=FMath::Abs(SoftDrop.Last().Hip-HardDrop.Last().Hip);
        UE_LOG(LogTemp,Display,TEXT("Street yield boot %d samples %d hip %.4f ribs %.4f shoe %.5f collar %.5f release %.5f"),
            CatchBoot,Samples,HipDip,RibDip,HeelShift,CollarShift,ReleaseGap);
        OK&=Samples>=3&&SoftDrop.Num()==HardDrop.Num()&&!HardDrop.Last().Held&&
            HipDip>1.&&HipDip<=4.5&&RibDip>1.&&HeelShift<.01&&CollarShift<.01&&ReleaseGap<.1;
        // Replay just the measured descent with no turn. Moving the mesh
        // origin down a grade or flexing at the knees must carry the same
        // free panel. The waist and trouser legs stay on the solved pose.
        FPedestrian Tail;
        Tail.Id=Runner.Id;
        Tail.Model=Runner.Model;
        Tail.Speed=421.f;
        const auto& JacketScan=LoadScan(Tail.Id)[0];
        const V GradeOrigin=Tail.Model->GetComponentLocation();
        const V KneeDip=CatchBoot?-Up*(HipDip/PedestrianHeight):V::ZeroVector;
        auto LowerCoat=[&](int SkinStep,int Drops) {
            Tail.Model->SetWorldLocation(GradeOrigin-(CatchBoot?V::ZeroVector:Up*(HipDip*Drops)));
            FTransform Lowered[10];
            for(auto& Joint:Lowered) Joint=FTransform(KneeDip*Drops);
            Deform(Tail,JacketScan,Lowered,Lane->Time+SkinStep*Dt,Lane->Tune.Gravity);
        };
        LowerCoat(0,0);
        const auto LevelCoat=Tail.Deformed;
        double SeamDrift=0.,BackTravel=0.;
        auto Bottom=[&](int Drops) {
            BackTravel=0.;
            V Mean=V::ZeroVector;
            int ClothCount=0;
            for(int i=0;i<JacketScan.P.Num();++i) {
                const V X=JacketScan.P[i];
                const V TailShift=(Tail.Deformed[i]-LevelCoat[i]-KneeDip*Drops)*PedestrianHeight;
                if(LooseBack(X)&&!Tail.Down&&Tail.Speed>0.) {
                    // The hanging panel can keep descending after the
                    // seam stops. The horizontal position stays fixed.
                    SeamDrift=FMath::Max(SeamDrift,TailShift.Size2D());
                    BackTravel=FMath::Max(BackTravel,-TailShift.Z);
                    OK&=TailShift.Z<=.001;
                } else if(X.Z>=.531||X.Z<.45||X.X>-.09) {
                    if(!Tail.Down&&Tail.Speed>0.) SeamDrift=FMath::Max(SeamDrift,TailShift.Size());
                } else if(X.X<-.102&&X.Z>.463&&X.Z<.48&&FMath::Abs(X.Y)>.028&&FMath::Abs(X.Y)<.091) {
                    Mean+=TailShift; ++ClothCount;
                    OK&=Tail.Normals[i].IsNormalized()&&FMath::Abs(Tail.Normals[i]|Tail.ClothTangents[i].TangentX)<.001;
                }
            }
            return Mean/FMath::Max(1,ClothCount);
        };
        LowerCoat(1,1); const V SwingOut=Bottom(1);
        OK&=BackTravel<.001;
        LowerCoat(2,1); const V ReturnIn=Bottom(1);
        OK&=BackTravel>1.&&BackTravel<=FMath::Min(HipDip,.015*PedestrianHeight);
        LowerCoat(10,2); const V StaleCoat=Bottom(2);
        OK&=BackTravel<.001;
        Tail.Speed=0.f;
        LowerCoat(11,3); const V StillCoat=Bottom(3);
        Tail.Down=true;Tail.Speed=421.f;
        LowerCoat(12,4); const V DownCoat=Bottom(4);
        Tail.Model->SetWorldLocation(GradeOrigin);
        UE_LOG(LogTemp,Display,TEXT("Street drop boot %d outward %.4f lift %.4f return %.4f fixed %.5f stale %.5f still %.5f down %.5f"),
            CatchBoot,-SwingOut.X,SwingOut.Z,-ReturnIn.X,SeamDrift,StaleCoat.Size(),StillCoat.Size(),DownCoat.Size());
        OK&=SwingOut.X<-.1&&SwingOut.Z>.03&&SwingOut.Size()<HipDip&&ReturnIn.X<0.&&ReturnIn.Size()<SwingOut.Size()&&
            SeamDrift<.001&&StaleCoat.IsNearlyZero(.001)&&StillCoat.IsNearlyZero(.001)&&DownCoat.IsNearlyZero(.001);
        // On a cross-step off a kerb, heel strike can start before
        // the airborne boot can reach the lower tread in one tick.
        CatchPose(0.,0.,true);
        constexpr float StepDt=1.f/60.f;
        const double KerbSide=CatchBoot?1.:-1.;
        const double DeckZ=LaneStart.Z-88.;
        auto* StepEdge=PrepareShape(TEXT("Cube"),TEXT("cement"),LaneStart+V(0.,79.*KerbSide,-78.5),
            V(600.,100.,19.),Rot::ZeroRotator);
        Solid(StepEdge,false);
        Runner.Cycle=(.999-.5*CatchBoot)*(2.*PI);
        const V FromLip(Runner.Body->GetComponentLocation().X+20.,LaneStart.Y+46.*KerbSide,
            DeckZ+BootPivot*PedestrianHeight+28.);
        Runner.Plants[CatchBoot]=FromLip;
        Lane->People(StepDt);
        const double Carried=V::Dist(FromLip,Runner.Plants[CatchBoot]);
        const bool EarlyPlant=Runner.Soles[CatchBoot].Support.IsValid();
        const int LowerLeg=2+4*CatchBoot;
        const V BootAt=Runner.Model->GetComponentTransform().TransformPosition(
            Runner.Bind[LowerLeg].TransformPosition(TipOf(LowerLeg)));
        const FQuat BootRoll=FQuat(Up,FMath::DegreesToRadians(Runner.FootYaw[CatchBoot]))*
            FQuat(V::RightVector,Runner.FootPitch[CatchBoot]);
        double EdgeGap=DBL_MAX;
        for(const V& X:Boot[CatchBoot]) {
            const V Sole=BootAt+BootRoll.RotateVector(X*PedestrianHeight);
            if((Sole.Y-LaneStart.Y)*KerbSide>29.) EdgeGap=FMath::Min(EdgeGap,Sole.Z-DeckZ-19.);
        }
        for(int BeatIndex=0;BeatIndex<5&&!Runner.Soles[CatchBoot].Support.IsValid();++BeatIndex) Lane->People(StepDt);
        const double Seated=Runner.Plants[CatchBoot].Z-DeckZ-BootPivot*PedestrianHeight;
        UE_LOG(LogTemp,Display,TEXT("Street lip boot %d travel %.3f early %d gap %.3f seat %.3f"),
            CatchBoot,Carried,int(EarlyPlant),EdgeGap,Seated);
        OK&=Carried>0.&&Carried<=1310.*StepDt+.001&&!EarlyPlant&&EdgeGap>=-1.&&EdgeGap<DBL_MAX&&
            Runner.Soles[CatchBoot].Support.Get()==Deck&&FMath::Abs(Seated)<.01;
        // A forefoot can reach a high tread before there is pavement
        // under the heel. Compare that first loaded pitch with a full
        // landing on the deck. Check the actual scanned sole.
        for(bool ToeOnly:{false,true}) {
            CatchPose(0.,0.,false);
            Runner.Cycle=(.994-.5*CatchBoot)*(2.*PI);
            Runner.FootPitch[CatchBoot]=-.10;
            const double Upper=ToeOnly?19.:0.;
            const V Bearing(Runner.Body->GetComponentLocation().X+32.,LaneStart.Y+8.*KerbSide,
                DeckZ+BootPivot*PedestrianHeight+Upper);
            if(ToeOnly) StepEdge->SetWorldLocation(V(Bearing.X+304.,Bearing.Y,DeckZ+9.5));
            auto* BearingDeck=ToeOnly?StepEdge:Deck;
            auto& ShoeLock=Runner.Soles[CatchBoot];
            ShoeLock.Support=BearingDeck;
            ShoeLock.Local=BearingDeck->GetComponentTransform().InverseTransformPosition(Bearing);
            Runner.Plants[CatchBoot]=Bearing;
            Lane->People(1.f/120.f);
            const V SeatedAt=Runner.Model->GetComponentTransform().TransformPosition(
                Runner.Bind[LowerLeg].TransformPosition(TipOf(LowerLeg)));
            const double SoleRoll=Runner.FootPitch[CatchBoot];
            const FQuat Tilted=FQuat(Up,FMath::DegreesToRadians(Runner.FootYaw[CatchBoot]))*
                FQuat(V::RightVector,SoleRoll);
            double SupportGap=DBL_MAX;
            for(const V& X:Boot[CatchBoot]) {
                const V Sole=SeatedAt+Tilted.RotateVector(X*PedestrianHeight);
                const auto Ground=Lane->Trace(Sole+Up*24.,Sole-Up*32.,0,Runner.Body);
                if(Ground.GetComponent()==BearingDeck&&Ground.IsValidBlockingHit())
                    SupportGap=FMath::Min(SupportGap,Sole.Z-Ground.ImpactPoint.Z);
            }
            UE_LOG(LogTemp,Display,TEXT("Street toe boot %d finite %d roll %.4f gap %.4f"),
                CatchBoot,int(ToeOnly),SoleRoll,SupportGap);
            OK&=ShoeLock.Support.Get()==BearingDeck&&FMath::Abs(SupportGap)<=1.&&(ToeOnly||SoleRoll<-.02);
        }
        StepEdge->DestroyComponent();
    }
    // Cross the same diagonal at a sprint from either side. Centre the
    // kerb on the ordinary flat landing so the ankle clears the rise
    // while the rear outer corner still needs a short step forward.
    for(int DiagonalHz:{24,60,120}) for(int CrossingBoot:{0,1}) {
        const float DiagonalDt=1.f/DiagonalHz;
        const double RoadLevel=LaneStart.Z-88.;
        auto ResetStride=[&]() {
            FPedestrian CrossingRun;
            CrossingRun.Id=Runner.Id;
            CrossingRun.Body=Runner.Body;
            CrossingRun.Model=Runner.Model;
            CrossingRun.Body->SetWorldLocation(LaneStart);
            CrossingRun.Last=LaneStart;
            CrossingRun.Plants[0]=CrossingRun.Plants[1]=LaneStart-Up*88.;
            CrossingRun.Model->SetWorldLocationAndRotation(CrossingRun.Plants[0],Rot::ZeroRotator);
            CrossingRun.Bind.Init(FTransform::Identity,10);
            CrossingRun.Speed=421.f;
            CrossingRun.Cycle=float((.60-.5*CrossingBoot)*2.*PI);
            CrossingRun.Alarm=1.f;
            CrossingRun.Heading=CrossingRun.Route=V::ForwardVector;
            CrossingRun.Danger=LaneStart-V::ForwardVector*600.;
            CrossingRun.Decision=1.f;
            Runner=MoveTemp(CrossingRun);
        };
        Lane->Camera=LaneStart+V::ForwardVector*3000.;
        // Repeat one loaded turn with the water on or below the tread.
        // Leave the raised fixture so the bed lies in the hydraulic range.
        {
            const V WetStart(LaneStart.X,LaneStart.Y,-3024.);
            auto* RainTrack=PrepareShape(TEXT("Cube"),TEXT("cement"),WetStart-Up*108.,V(920.,570.,40.),Rot::ZeroRotator);
            Solid(RainTrack,false);
            TGuardValue<V> WetEye(Lane->Camera,WetStart+V::ForwardVector*3000.);
            auto GripTrial=[&](float Saturation,bool FloodTurn,double UnderCm,float SlipSetting) {
                ResetStride();
                Runner.Last=WetStart;
                Runner.Body->SetWorldLocation(WetStart);
                Runner.Model->SetWorldLocation(WetStart-Up*88.);
                Runner.Plants[0]=Runner.Plants[1]=WetStart-Up*88.;
                Runner.Danger=WetStart-V::ForwardVector*600.;
                for(int Beat=0;Beat<DiagonalHz/2&&!Runner.Soles[CrossingBoot].Support.IsValid();++Beat)
                    Lane->People(DiagonalDt);
                OK&=Runner.HasPose&&Runner.Soles[CrossingBoot].Support.Get()==RainTrack&&
                    !Runner.Soles[1-CrossingBoot].Support.IsValid();
                TGuardValue<float> RainTurn(Lane->Wet,Saturation);
                TGuardValue<float> SlipTrial(Lane->Tune.WetSlip,SlipSetting);
                if(FloodTurn) {
                    const V FilmTread=Runner.Plants[CrossingBoot]-Up*(BootPivot*PedestrianHeight);
                    auto& Puddle=Lane->Bursts.AddDefaulted_GetRef();
                    Puddle.Origin=Flat(FilmTread);
                    Puddle.Bed.Init(float(WetStart.Z-88.-UnderCm),FFlood::Cells);
                    Puddle.H.Init(0.f,FFlood::Cells);
                    Puddle.Qx=Puddle.Qy=Puddle.H;
                    for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x)
                        Puddle.H[FFlood::Source+y*FFlood::N+x]=4.f;
                    OK&=FMath::Abs(FilmTread.Z-(WetStart.Z-88.))<.01&&
                        (Puddle.ImmersionDepth(FilmTread,1.)>.9)==(UnderCm==0.);
                }
                Runner.Route=V::RightVector*(CrossingBoot?1.:-1.);
                Runner.Decision=1.f;
                const V IntoTurn=Runner.Heading*Runner.Speed;
                Lane->People(DiagonalDt);
                if(FloodTurn) Lane->Bursts.RemoveAt(Lane->Bursts.Num()-1,1,EAllowShrinking::No);
                OK&=!Runner.Down&&Runner.Stumble<=0.&&Runner.Decision>0.f;
                return Runner.Heading*Runner.Speed-IntoTurn;
            };
            const V DryStep=GripTrial(0.f,false,0.,1.f),StormStep=GripTrial(1.f,false,0.,1.f);
            const V WaterStep=GripTrial(0.f,true,0.,1.f),UnderStep=GripTrial(0.f,true,24.,1.f);
            const V FreeGrip=GripTrial(0.f,true,0.,0.f);
            UE_LOG(LogTemp,Display,TEXT("Runner film %d Hz foot %d dry %.4f rain %.4f water %.4f under %.4f slip off %.4f"),
                DiagonalHz,CrossingBoot,DryStep.Size(),StormStep.Size(),WaterStep.Size(),UnderStep.Size(),FreeGrip.Size());
            OK&=StormStep.Size()>0.&&StormStep.Size()<DryStep.Size()&&StormStep.Equals(WaterStep,.001)&&
                DryStep.Equals(UnderStep,.001)&&DryStep.Equals(FreeGrip,.001);
            RainTrack->DestroyComponent();
        }
        // Enter the last airborne stride with either shoe leading.
        // On a descent neither sole can stop the hips above the road.
        // Keep the flat take and the boot arc as independent controls.
        auto FreeDescent=[&](double HeightCm,double DownCm,V& PlantAt) {
            ResetStride();
            Runner.Cycle=float((1.85-.5*CrossingBoot)*2.*PI);
            Lane->People(DiagonalDt);
            Runner.Model->AddWorldOffset(Up*HeightCm);
            auto HeightAtHip=[&]() {
                return Runner.Model->GetComponentTransform().TransformPosition(Runner.Bind[0].TransformPosition(Joints[0])).Z;
            };
            const double BeforeZ=HeightAtHip();
            OK&=Runner.HasPose&&!Runner.Soles[0].Support.IsValid()&&!Runner.Soles[1].Support.IsValid();
            Runner.JointSpeed[0].Z=-DownCm;
            Runner.Spin[0]=V::ZeroVector;
            Lane->People(DiagonalDt);
            PlantAt=Runner.Plants[CrossingBoot];
            OK&=Runner.HasPose&&!Runner.Down&&!Runner.Soles[0].Support.IsValid()&&!Runner.Soles[1].Support.IsValid();
            return (BeforeZ-HeightAtHip())/DiagonalDt;
        };
        V LowerA,LowerB,LevelA,LevelB;
        constexpr double IncomingDrop=105.6;
        const double LevelIdle=FreeDescent(0.,0.,LevelA);
        const double LevelFast=FreeDescent(0.,IncomingDrop,LevelB);
        const double LowerIdle=FreeDescent(4.,0.,LowerA);
        const double LowerFast=FreeDescent(4.,IncomingDrop,LowerB);
        const double FallLimit=FMath::Sqrt(2.*Lane->Tune.Gravity*PedestrianHeight*.06);
        const double Falling=FMath::Min(FallLimit,IncomingDrop+Lane->Tune.Gravity*double(DiagonalDt));
        UE_LOG(LogTemp,Display,TEXT("Street descent %d Hz boot %d incoming %.3f floor %.3f take %.3f lower %.3f level %.3f foot %.4f"),
            DiagonalHz,CrossingBoot,IncomingDrop,Falling,LowerIdle,LowerFast,LevelFast-LevelIdle,V::Dist(LowerA,LowerB));
        OK&=LowerIdle<IncomingDrop&&LowerFast>=Falling-.01&&LowerFast<=FallLimit+.01&&
            FMath::Abs(LevelFast-LevelIdle)<.01&&LevelA.Equals(LevelB,.001)&&LowerA.Equals(LowerB,.001);
        // Repeat the same sprint on the road and off a real 15 cm lip.
        // Measure the closing speed before the support changes and the
        // take-up speed of the fitted knee over its actual stance.
        TArray<double> LoadedArc;
        // Preserve the straight trials. Add a matched pair at the film
        // cadence, turning off the loaded boot on the third support pose.
        for(int ArrivalCase=0;ArrivalCase<(DiagonalHz==24?5:3);++ArrivalCase) {
            const bool OffLedge=ArrivalCase!=0;
            const bool CutBack=ArrivalCase>=3;
            const bool RemoveStroke=ArrivalCase==2||ArrivalCase==4;
            if(!RemoveStroke) LoadedArc.Reset();
            ResetStride();
            const double LipCm=OffLedge?15.:0.;
            auto* DropDeck=OffLedge?PrepareShape(TEXT("Cube"),TEXT("cement"),
                LaneStart+V(-165.,0.,-80.5),V(400.,370.,15.),Rot::ZeroRotator):nullptr;
            if(DropDeck) Solid(DropDeck,false);
            Runner.Last+=Up*LipCm;
            Runner.Body->SetWorldLocation(Runner.Last);
            Runner.Model->AddWorldOffset(Up*LipCm);
            for(V& AtLip:Runner.Plants) AtLip+=Up*LipCm;
            bool MetLip=false,LeftLip=false,LowerPlant=false;
            double GradeLeft=0.,ClosingAtHeel=0.,AcceptedSpeed=0.;
            for(int Beat=0;Beat<DiagonalHz/2&&!Runner.Down;++Beat) {
                const double StartCycle=Runner.Cycle;
                const FTransform RibFrame=Runner.Bind[0]*Runner.Model->GetComponentTransform();
                const V LeverAtHip=RibFrame.TransformVector((Joints[9]-Joints[0])*.5);
                const double DownAtHip=Runner.HasPose?(Runner.Spin[0]^LeverAtHip).Z-Runner.JointSpeed[0].Z:0.;
                const double GradeAtHip=Runner.Model->GetComponentLocation().Z-RoadLevel;
                Lane->People(DiagonalDt);
                const auto& ArrivingShoe=Runner.Soles[CrossingBoot];
                const auto* PushingShoe=Runner.Soles[1-CrossingBoot].Support.Get();
                MetLip|=PushingShoe==(DropDeck?DropDeck:Deck);
                LeftLip|=MetLip&&!PushingShoe&&!ArrivingShoe.Support.IsValid();
                if(!LeftLip||ArrivingShoe.Support.Get()!=Deck) continue;
                LowerPlant=true;
                GradeLeft=GradeAtHip;
                ClosingAtHeel=DownAtHip;
                const double BearingTime=(ArrivingShoe.Release-ArrivingShoe.YieldStart)*
                    DiagonalDt*(2.*PI)/(Runner.Cycle-StartCycle);
                AcceptedSpeed=BearingTime>0.?ArrivingShoe.YieldTravel/BearingTime:0.;
                break;
            }
            UE_LOG(LogTemp,Display,TEXT("Street catch grade %d Hz boot %d lip %.1f remaining %.3f incoming %.3f knee %.3f"),
                DiagonalHz,CrossingBoot,LipCm,GradeLeft,ClosingAtHeel,AcceptedSpeed);
            OK&=LowerPlant&&Runner.HasPose&&!Runner.Down&&(OffLedge?
                GradeLeft<LipCm&&ClosingAtHeel>0.&&FMath::Abs(AcceptedSpeed-ClosingAtHeel)<.05:
                AcceptedSpeed==0.);
            if(OffLedge&&LowerPlant) {
                // Repeat the same physical catch through release. On
                // the second pass unload the bend after first contact.
                // A rate limit may delay recovery but a hip offset cannot
                // accumulate to more than the peak of the knee stroke.
                const double BearingPeak=(1.+FMath::Sqrt(33.))/16.;
                auto& LoadedShoe=Runner.Soles[CrossingBoot];
                const double TravelCm=LoadedShoe.YieldTravel;
                auto StrokeAt=[TravelCm](double U) {return TravelCm*U*FMath::Square(1.-U)*(1.+2.*U);};
                const double YieldLimit=StrokeAt(BearingPeak);
                if(RemoveStroke) LoadedShoe.YieldTravel=0.;
                double MaxBend=0.,LastBend=0.;
                int RunInterval=0;
                for(;RunInterval<DiagonalHz/2&&!Runner.Down;++RunInterval) {
                    if(!LoadedShoe.Support.IsValid()) break;
                    const double StepHip=Runner.Model->GetComponentTransform().TransformPosition(
                        Runner.Bind[0].TransformPosition(Joints[0])).Z;
                    if(CutBack&&RunInterval==1) Runner.Route=V::RightVector*(CrossingBoot?-1.:1.);
                    if(!RemoveStroke) LoadedArc.Add(StepHip);
                    else if(LoadedArc.IsValidIndex(RunInterval)) {
                        LastBend=StepHip-LoadedArc[RunInterval];
                        MaxBend=FMath::Max(MaxBend,LastBend);
                        if(CutBack&&RunInterval==2) {
                            // First rebound. Credit the released knee travel OR the
                            // rise required to stay within peak bend, never both.
                            const double BootPhase=FMath::Frac(Runner.Cycle/(2.*PI)+.5*CrossingBoot);
                            const double U=(BootPhase-LoadedShoe.YieldStart)/(LoadedShoe.Release-LoadedShoe.YieldStart);
                            const double RiseCm=LoadedArc[2]-LoadedArc[1];
                            const double AllowCm=FMath::Max(YieldLimit-StrokeAt(U),StepHip-YieldLimit-LoadedArc[1]);
                            UE_LOG(LogTemp,Display,TEXT("Street rebound boot %d phase %.4f turn %.3f rise %.3f allowed %.3f cm"),
                                CrossingBoot,U,Runner.Heading.Y,RiseCm,AllowCm);
                            OK&=U>BearingPeak&&U<1.&&Runner.Heading.Y*(CrossingBoot?-1.:1.)>0.&&RiseCm<=AllowCm+.05;
                        }
                    }
                    Lane->People(DiagonalDt);
                }
                if(CutBack&&!LoadedShoe.Support.IsValid()&&LoadedArc.Num()>=3) {
                    // After the toe leaves the kerb, the next airborne
                    // pose cannot gain a second push from that foot.
                    const double FreeHip=Runner.Model->GetComponentTransform().TransformPosition(
                        Runner.Bind[0].TransformPosition(Joints[0])).Z;
                    if(!RemoveStroke) {
                        UE_LOG(LogTemp,Display,TEXT("Street rebound flight boot %d hip %.3f %.3f %.3f %.3f free %.3f"),
                            CrossingBoot,LoadedArc[0],LoadedArc[1],LoadedArc[2],LoadedArc.Last(),FreeHip);
                        OK&=!Runner.Soles[1-CrossingBoot].Support.IsValid()&&
                            FreeHip-LoadedArc.Last()<=LoadedArc.Last()-LoadedArc[LoadedArc.Num()-2]+.01;
                        Lane->People(DiagonalDt);
                        const double FollowHip=Runner.Model->GetComponentTransform().TransformPosition(
                            Runner.Bind[0].TransformPosition(Joints[0])).Z;
                        UE_LOG(LogTemp,Display,TEXT("Street rebound coast boot %d rise %.3f first %.3f second %.3f"),
                            CrossingBoot,LoadedArc.Last()-LoadedArc[LoadedArc.Num()-2],FreeHip-LoadedArc.Last(),FollowHip-FreeHip);
                        OK&=!Runner.Soles[0].Support.IsValid()&&!Runner.Soles[1].Support.IsValid()&&
                            FollowHip-FreeHip<=FreeHip-LoadedArc.Last()+.01;
                    }
                }
                if(RemoveStroke) {
                    if(CutBack) OK&=RunInterval>=3;
                    UE_LOG(LogTemp,Display,TEXT("Street knee stroke %d Hz boot %d samples %d bend %.3f bound %.3f last %.3f"),
                        DiagonalHz,CrossingBoot,RunInterval,MaxBend,YieldLimit,LastBend);
                    OK&=RunInterval==LoadedArc.Num()&&RunInterval>1&&!Runner.Down&&!LoadedShoe.Support.IsValid()&&
                        MaxBend>0.&&MaxBend<=YieldLimit+.01;
                }
            }
            if(DropDeck) DropDeck->DestroyComponent();
        }
        // Cross the normal street gradient in the downhill direction.
        // The feet change height but they land on a single plane. There
        // is no step to add a second compression to the recorded stride.
        {
            ResetStride();
            const Rot Downhill(-1.47,0.,0.);
            const V PaverTop=LaneStart-Up*73.;
            auto* Paver=PrepareShape(TEXT("Cube"),TEXT("cement"),PaverTop-Downhill.RotateVector(Up*7.5),
                V(500.,370.,15.),Downhill);
            Solid(Paver,false);
            Runner.Last+=Up*15.;
            Runner.Body->SetWorldLocation(Runner.Last);
            Runner.Model->AddWorldOffset(Up*15.);
            for(V& SoleOnPaver:Runner.Plants) SoleOnPaver+=Up*15.;
            bool Launched=false,AirOnGrade=false,Arrived=false;
            double PriorLevel=0.,FallCm=0.,GradeGive=0.;
            for(int Beat=0;Beat<DiagonalHz/2&&!Runner.Down;++Beat) {
                Lane->People(DiagonalDt);
                if(Runner.Soles[1-CrossingBoot].Support.Get()==Paver) {
                    Launched=true;
                    PriorLevel=Runner.Plants[1-CrossingBoot].Z;
                } else if(Launched&&!Runner.Soles[CrossingBoot].Support.IsValid()) AirOnGrade=true;
                if(!AirOnGrade||Runner.Soles[CrossingBoot].Support.Get()!=Paver) continue;
                Arrived=true;
                FallCm=PriorLevel-Runner.Plants[CrossingBoot].Z;
                GradeGive=Runner.Soles[CrossingBoot].YieldTravel;
                break;
            }
            UE_LOG(LogTemp,Display,TEXT("Street crossfall %d Hz boot %d touched %d height %.3f yield %.3f"),
                DiagonalHz,CrossingBoot,int(Arrived),FallCm,GradeGive);
            OK&=Arrived&&FallCm>1.&&GradeGive==0.;
            Paver->DestroyComponent();
        }
        // The capsule has cleared a kerb, but the hips still carry the
        // previous grade. Compare the free ankle on the same take before
        // the toe has to climb or the heel has to meet the lower tread.
        for(double OldTread:{-15.,15.}) {
            double FlightZ[2]{},MinimumGap=DBL_MAX,RetainedGrade=0.;
            const int SwingShin=2+4*CrossingBoot;
            for(int OffsetPass:{0,1}) {
                ResetStride();
                Runner.Cycle=float((1.+(OldTread<0. ? .46 : .645)-.5*CrossingBoot)*2.*PI);
                Lane->People(DiagonalDt);
                Runner.Model->AddWorldOffset(Up*(OldTread*OffsetPass));
                Lane->People(DiagonalDt);
                const FTransform& Pass=Runner.Model->GetComponentTransform();
                const V Ankle=Pass.TransformPosition(Runner.Bind[SwingShin].TransformPosition(TipOf(SwingShin)));
                const FQuat Tilt=FQuat(Up,FMath::DegreesToRadians(Runner.FootYaw[CrossingBoot]))*
                    FQuat(V::RightVector,Runner.FootPitch[CrossingBoot]);
                for(const V& X:Boot[CrossingBoot])
                    MinimumGap=FMath::Min(MinimumGap,Ankle.Z+Tilt.RotateVector(X).Z*PedestrianHeight-RoadLevel);
                FlightZ[OffsetPass]=Ankle.Z-Pass.GetLocation().Z;
                if(OffsetPass) RetainedGrade=Pass.GetLocation().Z-RoadLevel;
                OK&=Runner.HasPose&&!Runner.Down&&!Runner.Soles[CrossingBoot].Support.IsValid();
            }
            for(int Beat=0;Beat<DiagonalHz/2&&!Runner.Soles[CrossingBoot].Support.IsValid();++Beat)
                Lane->People(DiagonalDt);
            UE_LOG(LogTemp,Display,TEXT("Street flight %d Hz boot %d grade %.3f ankle %.3f gap %.3f"),
                DiagonalHz,CrossingBoot,RetainedGrade,FlightZ[1]-FlightZ[0],MinimumGap);
            OK&=RetainedGrade*FMath::Sign(OldTread)>9.&&MinimumGap>1.&&MinimumGap<DBL_MAX&&
                FMath::Abs(FlightZ[1]-FlightZ[0])<.5&&Runner.Soles[CrossingBoot].Support.Get()==Deck;
        }
        ResetStride();
        for(int Beat=0;Beat<DiagonalHz/2&&!Runner.Soles[CrossingBoot].Support.IsValid();++Beat)
            Lane->People(DiagonalDt);
        OK&=Runner.Soles[CrossingBoot].Support.Get()==Deck;
        const V InwardRim=Rot(0.,CrossingBoot?-62.6:62.6,0.).Vector();
        const V FlatPlant=Runner.Plants[CrossingBoot];
        const V TreadPlane=V(FlatPlant.X,FlatPlant.Y,RoadLevel)-InwardRim*5.;
        auto* RiseDeck=PrepareShape(TEXT("Cube"),TEXT("cement"),TreadPlane+InwardRim*140.+Up*7.5,
            V(280.,520.,15.),InwardRim.Rotation());
        Solid(RiseDeck,false);
        ResetStride();
        int HighPlant=0;
        double HighHeel=DBL_MAX,PlantGap=0.,ArcExcess=0.,FlightGap=DBL_MAX;
        bool ReleasedHigh=false;
        for(int Beat=0;Beat<DiagonalHz*2/3&&!Runner.Down;++Beat) {
            const V LastHeel=Runner.Plants[CrossingBoot];
            Lane->People(DiagonalDt);
            if(Beat) ArcExcess=FMath::Max(ArcExcess,V::Dist(LastHeel,Runner.Plants[CrossingBoot])-1310.*DiagonalDt);
            const auto* LandedOn=Runner.Soles[CrossingBoot].Support.Get();
            if(HighPlant&&!LandedOn) {ReleasedHigh=true;break;}
            const int CalfBone=2+4*CrossingBoot;
            const V HeelSet=Runner.Model->GetComponentTransform().TransformPosition(
                Runner.Bind[CalfBone].TransformPosition(TipOf(CalfBone)));
            const FQuat BootBasis=FQuat(Up,FMath::DegreesToRadians(Runner.FootYaw[CrossingBoot]))*
                FQuat(V::RightVector,Runner.FootPitch[CrossingBoot]);
            double FootGap=DBL_MAX;
            for(const V& X:Boot[CrossingBoot]) {
                const V Sole=HeelSet+BootBasis.RotateVector(X*PedestrianHeight);
                const double OnGrade=(Sole-TreadPlane)|InwardRim;
                FootGap=FMath::Min(FootGap,Sole.Z-RoadLevel-(OnGrade>=0.?15.:0.));
                if(LandedOn&&!HighPlant) HighHeel=FMath::Min(HighHeel,OnGrade);
            }
            if(!LandedOn) FlightGap=FMath::Min(FlightGap,FootGap);
            else {
                OK&=LandedOn==RiseDeck;
                ++HighPlant;
                PlantGap=FMath::Max(PlantGap,FMath::Abs(FootGap));
            }
        }
        const double GradeGain=Runner.Model->GetComponentLocation().Z-RoadLevel;
        const double OfferedRise=FMath::Min(15.,91.*HighPlant*DiagonalDt);
        UE_LOG(LogTemp,Display,TEXT("Street diagonal %d Hz boot %d loaded %d heel %.3f air %.3f seat %.3f arc %.3f grade %.3f of %.3f"),
            DiagonalHz,CrossingBoot,HighPlant,HighHeel,FlightGap,PlantGap,ArcExcess,GradeGain,OfferedRise);
        OK&=ReleasedHigh&&HighHeel>=-1.&&FlightGap>=-1.&&FlightGap<DBL_MAX&&PlantGap<=1.&&
            ArcExcess<.01&&FMath::Abs(GradeGain-OfferedRise)<.1;
        RiseDeck->DestroyComponent();
    }
    // Both rises clear the waist sweep. Only the low kerb is reachable
    // by the root. Allow the ordinary escape decision and strides to
    // choose a route before either leg arrives at the leading edge.
    for(int CourseHz:{24,60,120}) for(double PlinthHeight:{19.,34.}) {
        auto* Plinth=PrepareShape(TEXT("Cube"),TEXT("cement"),LaneStart+V(302.,0.,-88.+.5*PlinthHeight),
            V(240.,68.,PlinthHeight),Rot::ZeroRotator);
        Solid(Plinth,false);
        FPedestrian StepRunner;
        StepRunner.Id=Runner.Id;
        StepRunner.Body=Runner.Body;
        StepRunner.Model=Runner.Model;
        StepRunner.Body->SetWorldLocation(LaneStart);
        StepRunner.Last=LaneStart;
        StepRunner.Plants[0]=StepRunner.Plants[1]=LaneStart-Up*88.;
        StepRunner.Model->SetWorldLocationAndRotation(StepRunner.Plants[0],Rot::ZeroRotator);
        StepRunner.Bind.Init(FTransform::Identity,10);
        StepRunner.Speed=421.f;
        StepRunner.Alarm=1.f;
        StepRunner.Heading=V::ForwardVector;
        StepRunner.Danger=LaneStart-V::ForwardVector*600.;
        Runner=MoveTemp(StepRunner);
        Lane->Camera=LaneStart+V::ForwardVector*3000.;
        V StepCourse=V::ZeroVector;
        double PathBend=0.;
        for(int Beat=0;Beat<CourseHz*3/4&&!Runner.Down&&Runner.Last.X<LaneStart.X+208.;++Beat) {
            const V BeforeStep=Runner.Heading;
            Lane->People(1.f/CourseHz);
            if(!Beat) StepCourse=Runner.Route;
            PathBend=FMath::Max(PathBend,FMath::Abs(FMath::FindDeltaAngleDegrees(
                BeforeStep.Rotation().Yaw,Runner.Heading.Rotation().Yaw)));
        }
        const V PathStep=Runner.Last-LaneStart;
        UE_LOG(LogTemp,Display,TEXT("Runner plinth %d Hz height %.1f course %.2f step %s peak turn %.2f"),
            CourseHz,PlinthHeight,StepCourse.Rotation().Yaw,*PathStep.ToCompactString(),PathBend);
        OK&=!Runner.Down&&PathStep.X>=208.&&PathBend<=312./CourseHz+.01&&
            (PlinthHeight==19.?(StepCourse.X>.99&&FMath::Abs(PathStep.Z-PlinthHeight)<.1):
                (FMath::Abs(StepCourse.Y)>.5&&FMath::Abs(PathStep.Y)>34.+28.&&FMath::Abs(PathStep.Z)<.1));
        Plinth->DestroyComponent();
    }
    // The bridge parapet stops a sliding shin below the chest sweep.
    // The same impulse must pass a kerb, and keep its tangent in both lanes.
    for(int PushHz:{24,60,120}) for(int Side:{-1,1}) {
        V FreeSlide=V::ZeroVector;
        for(double WallHeight:{19.,67.}) {
            auto* LowWall=PrepareShape(TEXT("Cube"),TEXT("cement"),LaneStart+V(56.,0.,-103.+.5*(WallHeight+15.)),
                V(50.,180.,WallHeight+15.),Rot::ZeroRotator);
            Solid(LowWall,false);
            FPedestrian Still;
            Still.Id=Runner.Id;
            Still.Body=Runner.Body;
            Still.Model=Runner.Model;
            Still.Body->SetWorldLocation(LaneStart);
            Still.Last=LaneStart;
            Still.Plants[0]=Still.Plants[1]=LaneStart-Up*88.;
            Still.Model->SetWorldLocationAndRotation(Still.Plants[0],Rot::ZeroRotator);
            Still.Bind.Init(FTransform::Identity,10);
            Still.Heading=Still.Route=V::ForwardVector;
            Still.Alarm=.05f;
            Still.Danger=LaneStart-V::ForwardVector*600.;
            Runner=MoveTemp(Still);
            Lane->Camera=LaneStart+V::ForwardVector*3000.;
            const V Normal=Dir(V(1.,.45*Side,0.));
            const float Radius=Runner.Body->GetScaledCapsuleRadius();
            float WalkWidth=Radius;
            const auto Stop=Lane->WalkClearance(Runner,LaneStart,LaneStart+Normal*25.,WalkWidth);
            CheckShoulder(Runner,Normal,421.*.54,-Side,0.,LaneStart-Normal*28.+Up*29.,false);
            Runner.Decision=1.f;
            for(int Beat=0;Beat<PushHz/6;++Beat) Lane->People(1.f/PushHz);
            const V Travel=Runner.Body->GetComponentLocation()-LaneStart;
            const double Gap=31.-Radius-Travel.X;
            UE_LOG(LogTemp,Display,TEXT("Rebound parapet %d Hz side %d height %.1f blocked %d gap %.3f step %.3f %.3f"),
                PushHz,Side,WallHeight,int(Stop.bBlockingHit),Gap,Travel.X,Travel.Y);
            OK&=!Runner.Down&&Runner.Speed==0.&&Runner.Stumble>0.&&FMath::Abs(Travel.Z)<.1;
            if(WallHeight==19.) {
                FreeSlide=Travel;
                OK&=!Stop.bBlockingHit&&Gap<-4.&&Side*Travel.Y>3.;
            } else OK&=Stop.GetComponent()==LowWall&&!Stop.bStartPenetrating&&Gap>=-.01&&Gap<.2&&
                FMath::Abs(Travel.Y-FreeSlide.Y)<.1;
            LowWall->DestroyComponent();
        }
    }
    // At a glancing catch, the runner is still moving after the kick.
    // Present the same lane at the first recovery step without rebound.
    for(int RateHz:{24,60,120}) for(int Side:{-1,1}) for(double HeightCm:{19.,67.}) {
        FPedestrian Moving;
        Moving.Id=Runner.Id;
        Moving.Body=Runner.Body;
        Moving.Model=Runner.Model;
        Moving.Body->SetWorldLocation(LaneStart);
        Moving.Last=LaneStart;
        Moving.Plants[0]=Moving.Plants[1]=LaneStart-Up*88.;
        Moving.Bind.Init(FTransform::Identity,10);
        Moving.Heading=Moving.Route=Dir(V(1.,.45*Side,0.));
        Moving.Model->SetWorldLocationAndRotation(Moving.Plants[0],Moving.Heading.Rotation());
        Moving.Alarm=1.f;
        Moving.Speed=378.f;
        Moving.Danger=LaneStart-Moving.Heading*600.;
        Runner=MoveTemp(Moving);
        Lane->Camera=LaneStart+V::ForwardVector*3000.;
        CheckShoulder(Runner,Runner.Heading,99.5,Side,0.,LaneStart-Runner.Heading*28.+Up*29.,false);
        Runner.Decision=1.f;
        for(int Beat=0;Beat<RateHz/4;++Beat) Lane->People(1.f/RateHz);
        const V From=Runner.Last;
        const double Face=Runner.Body->GetScaledCapsuleRadius()+1.;
        auto* TestWall=PrepareShape(TEXT("Cube"),TEXT("cement"),From+V(Face+25.,0.,-103.+.5*(HeightCm+15.)),
            V(50.,180.,HeightCm+15.),Rot::ZeroRotator);
        Solid(TestWall,false);
        const double Remaining=Runner.Stumble;
        const double Approach=Runner.Speed*Runner.Heading.X/RateHz;
        Lane->People(1.f/RateHz);
        const V RecoveryStep=Runner.Body->GetComponentLocation()-From;
        const double Margin=Face-Runner.Body->GetScaledCapsuleRadius()-RecoveryStep.X;
        UE_LOG(LogTemp,Display,TEXT("Recover parapet %d Hz side %d height %.1f left %.3f approach %.3f gap %.3f step %s"),
            RateHz,Side,HeightCm,Remaining,Approach,Margin,*RecoveryStep.ToCompactString());
        OK&=!Runner.Down&&Remaining>0.&&Remaining<=.25&&Approach>2.&&Side*RecoveryStep.Y>.2&&FMath::Abs(RecoveryStep.Z)<.1&&
            (HeightCm==19.?Margin<-.5:Margin>=-.01&&Margin<.2);
        TestWall->DestroyComponent();
    }
    // At the start of an alarm a bystander has no stride yet. Give
    // them the share of a runner's hit they would receive at rest.
    // The raised rail in one lane must take only the inward component.
    auto* Rail=PrepareShape(TEXT("Cube"),TEXT("iron"),LaneStart+V(41.,-100.,29.),V(20.,100.,44.),Rot::ZeroRotator);
    Solid(Rail,false);
    for(int Side : {-1,1}) {
        const V At=LaneStart+V(0.,100.*Side,0.);
        FPedestrian Still;
        Still.Id=Runner.Id;
        Still.Body=Runner.Body;
        Still.Model=Runner.Model;
        Still.Body->SetWorldLocation(At);
        Still.Last=At;
        Still.Plants[0]=Still.Plants[1]=At-Up*88.;
        Still.Model->SetWorldLocationAndRotation(Still.Plants[0],Rot::ZeroRotator);
        Still.Bind.Init(FTransform::Identity,10);
        Still.Heading=Still.Route=V::ForwardVector;
        Still.Alarm=.05f;
        Still.Danger=At-V::ForwardVector*600.;
        Runner=MoveTemp(Still);
        Lane->Camera=At+V::ForwardVector*3000.;
        const V Normal=Dir(V(1.,.45*Side,0.));
        CheckShoulder(Runner,Normal,421.*.54,-Side,0.,At-Normal*28.+Up*29.,false);
        Runner.Decision=1.f;
        const V Push=Normal*(232.*Runner.OffBalance*Dt);
        Lane->People(Dt);
        const V Travel=Runner.Body->GetComponentLocation()-At;
        const double Gap=31.-Travel.X-Runner.Body->GetScaledCapsuleRadius();
        UE_LOG(LogTemp,Display,TEXT("Rebound rail %d speed %.2f gap %.3f step %.3f %.3f free %.3f %.3f"),
            Side,Runner.Speed,Gap,Travel.X,Travel.Y,Push.X,Push.Y);
        OK&=Runner.Speed==0.&&Runner.Stumble>0.&&!Runner.Down&&Push.X>3.&&
            FMath::Abs(Travel.Y-Push.Y)<.1&&
            (Side<0?(Gap>=0.&&Gap<1.5&&Travel.X>0.):FMath::Abs(Travel.X-Push.X)<.1);
    }
    // A hard knock opens the hip. The cut normal map uses a different
    // projection from the coat, both at creation and as the body rolls.
    {
        const auto& TornScan=LoadScan(Runner.Id)[0];
        Runner.Down=true;
        Runner.Cuts.Add({V(.006,-.109,.466),18.f});
        SplitFabric(Runner,TornScan);
        Runner.Model->SetMaterial(1,Surface(TEXT("cut")));
        int Mirrored[2]{};
        double WorstSkew=0.;
        for(int RollStep=0;RollStep<2;++RollStep) {
            const FQuat RigidTurn=FQuat(Up,RollStep*.81)*FQuat(V::RightVector,RollStep*.67);
            FTransform FallPose[10];
            for(auto& FallJoint:FallPose) FallJoint=FTransform(RigidTurn);
            Deform(Runner,TornScan,FallPose,Lane->Time+(RollStep+1)*Dt,Lane->Tune.Gravity);
            const auto* Torn=Runner.Model->GetProcMeshSection(1);
            if(!Torn||Torn->ProcVertexBuffer.Num()!=Runner.TornPoints.Num()) {OK=false;break;}
            const V U=RigidTurn.RotateVector(V(1.,.62,0.)),W=RigidTurn.RotateVector(V(0.,.49,1.));
            for(int j=0;j<Torn->ProcVertexBuffer.Num();++j) {
                const auto& Drawn=Torn->ProcVertexBuffer[j];
                const V N=Drawn.Normal,T=Drawn.Tangent.TangentX;
                OK&=N.IsNormalized()&&T.IsNormalized()&&Drawn.UV0.Equals(Runner.FleshUV[j],1.e-6);
                WorstSkew=FMath::Max(WorstSkew,FMath::Abs(N|T));
                if(FMath::Abs((U^W)|N)<.001) continue;
                WorstSkew=FMath::Max(WorstSkew,FMath::Abs(W|T));
                const bool Flip=Drawn.Tangent.bFlipTangentY;
                ++Mirrored[int(Flip)];
                OK&=(U|T)>0.&&((N^T)|W)*(Flip?-1.:1.)>0.;
            }
        }
        UE_LOG(LogTemp,Display,TEXT("Torn grain fronts %d backs %d skew %.6f"),Mirrored[0],Mirrored[1],WorstSkew);
        OK&=Mirrored[0]>0&&Mirrored[1]>0&&WorstSkew<.001;
    }
    Rail->DestroyComponent();
    Runner.Model->DestroyComponent();
    Runner.Body->DestroyComponent();
    Deck->DestroyComponent();
    UE_LOG(LogTemp,Display,TEXT("Sustained sprint samples %d flight %d drift %.4f gap %.4f hip %.3f pitch %.3f"),
        Beats[0].Num(),Longest,AirSpeedChange,SoleError,HipJump,PitchJump);
    OK&=Longest>0&&Longest<=5&&AirSpeedChange<.1&&SoleError<=1.&&HipJump<=7.&&PitchJump<5.;
    for(int b=0;b<2;++b) {
        const auto& Track=Beats[b];
        int First=INDEX_NONE,Cycles=0,Releases=0,Drives=0,Folds=0,Balanced=0,Pitching=0;
        for(int i=1;i<Track.Num();++i) {
            if(i>=3&&!Track[i].Loaded&&Track[i-1].Loaded&&Track[i-3].Loaded) {
                ++Releases;
                if(Track[i-1].Reach-Track[i-3].Reach>.04&&Track[i-1].Roll>.34) ++Drives;
            }
            if(Track[i].Phase>=Track[i-1].Phase) continue;
            const int From=First;
            First=i;
            if(From==INDEX_NONE) continue;
            ++Cycles;
            int Plant=INDEX_NONE,Peak=From;
            double Knee=DBL_MAX,Sum=0.;
            FBox2D Span(ForceInit);
            for(int j=From;j<i;++j) {
                if(Plant==INDEX_NONE&&Track[j].Loaded) Plant=j;
                if(Track[j].Heel>Track[Peak].Heel) Peak=j;
                Knee=FMath::Min(Knee,Track[j].Reach);
                Sum+=Track[j].Lean;
                Span+=FVector2D(Track[j].Hip,Track[j].Lean);
            }
            if(Plant==INDEX_NONE||i-From<12) {OK=false;continue;}
            const double HeelRise=Track[Peak].Heel-Track[Plant].Heel;
            const double Mean=Sum/(i-From);
            const FVector2D Arc=Span.GetSize();
            if(HeelRise>34.&&HeelRise<58.&&Track[Peak].Phase>.35&&Track[Peak].Phase<.65&&Knee<.68) ++Folds;
            if(Arc.X>=3.&&Arc.X<=8.&&Mean>=16.&&Mean<=26.) ++Balanced;
            if(Arc.Y>=4.&&Arc.Y<=9.) ++Pitching;
        }
        UE_LOG(LogTemp,Display,TEXT("Sustained sprint foot %d drives %d/%d cycles %d folds %d balance %d pitch %d"),
            b,Drives,Releases,Cycles,Folds,Balanced,Pitching);
        OK&=Releases>=10&&Drives>=.8*Releases&&Cycles>=10&&Folds>=.8*Cycles&&Balanced>=.8*Cycles&&Pitching>=.8*Cycles;
    }
    return OK;
}
