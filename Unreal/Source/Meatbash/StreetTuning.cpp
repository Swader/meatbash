#include "StreetTuning.h"
#include "Screen.h"
#include "Simulation.h"
#include "Misc/DefaultValueHelper.h"
#include "GameFramework/WorldSettings.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "Chaos/ChaosEngineInterface.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"

namespace {
struct FStreetSetting {
    const TCHAR *Group,*Key,*Name,*Description;
    float FStreetTuning::*Member;
    float Low,High,Step;
};
constexpr FStreetSetting StreetSettings[]={
#define STREET_SETTING(Group,Key,Initial,Low,High,Step,Label,Hint) \
    {TEXT(Group),TEXT(#Key),TEXT(Label),TEXT(Hint),&FStreetTuning::Key,float(Low),float(High),float(Step)},
#include "StreetTuning.inl"
#undef STREET_SETTING
};
constexpr int SettingCount=UE_ARRAY_COUNT(StreetSettings);
bool SameGroup(int A,int B) {return FCString::Strcmp(StreetSettings[A].Group,StreetSettings[B].Group)==0;}
int StartRow(int Row) {
    while(Row>0&&SameGroup(Row,Row-1)) --Row;
    return Row;
}
int NextPage(int Row) {
    int Next=Row+1;
    while(Next<SettingCount&&SameGroup(Row,Next)) ++Next;
    return Next%SettingCount;
}
FString Number(float Value) {
    for(int Digits=0;Digits<=9;Digits++) {
        const FString S=FString::Printf(TEXT("%.*f"),Digits,double(Value));
        if(FCString::Atof(*S)==Value) return S;
    }
    return FString::Printf(TEXT("%.9g"),double(Value));
}
}

// A partial file inherits values from its base. Commit only after
// validating every entry so a bad line cannot change half the world.
bool FStreetTuning::Load(const FString& Path,FString& Reason)
{
    TArray<FString> Lines;
    if(!FFileHelper::LoadFileToStringArray(Lines,*Path)) {
        Reason=TEXT("Cannot read ")+FPaths::GetCleanFilename(Path);
        return false;
    }
    FStreetTuning Next=*this;
    TSet<FString> Seen;
    for(int Line=0;Line<Lines.Num();Line++) {
        const FString Text=Lines[Line].TrimStartAndEnd();
        if(Text.IsEmpty()||Text.StartsWith(TEXT("#"))) continue;
        FString Key,Value;
        const FString Where=FString::Printf(TEXT("%s line %d   "),*FPaths::GetCleanFilename(Path),Line+1);
        if(!Text.Split(TEXT("="),&Key,&Value)) {Reason=Where+TEXT("Expected Name = value");return false;}
        Key.TrimStartAndEndInline();Value.TrimStartAndEndInline();
        const FStreetSetting* Field=nullptr;
        for(const auto& Setting:StreetSettings) if(Key.Equals(Setting.Key,ESearchCase::CaseSensitive)) {Field=&Setting;break;}
        if(!Field||Seen.Contains(Key)) {
            Reason=Where+(Field?TEXT("Duplicate "):TEXT("Unknown "))+Key.Left(32);
            return false;
        }
        Seen.Add(Key);
        double Parsed=0.;
        if(!FDefaultValueHelper::ParseDouble(Value,Parsed)||!FMath::IsFinite(Parsed)||Parsed<-FLT_MAX||Parsed>FLT_MAX||
           float(Parsed)<Field->Low||float(Parsed)>Field->High) {
            Reason=Where+Key+TEXT(" must be ")+Number(Field->Low)+TEXT(" to ")+Number(Field->High);
            return false;
        }
        Next.*(Field->Member)=float(Parsed);
    }
    *this=Next;
    return true;
}

bool FStreetTuning::Store(const FString& Path,const FStreetTuning* Base,FString& Reason) const
{
    FString Text=Base?TEXT("# Meatbash overrides. Remove # from an inherited setting to override it.\n"):
        TEXT("# Meatbash gameplay defaults. Restart or reload from the tuning menu after editing.\n");
    for(int i=0;i<SettingCount;i++) {
        const auto& F=StreetSettings[i];
        if(!i||!SameGroup(i,i-1)) Text+=FString::Printf(TEXT("\n# %s\n"),F.Group);
        const float V=this->*(F.Member);
        Text+=FString::Printf(TEXT("# %s   [%s .. %s]   %s\n%s%s = %s\n"),F.Name,*Number(F.Low),*Number(F.High),
            F.Description,Base&&V==Base->*(F.Member)?TEXT("# "):TEXT(""),F.Key,*Number(V));
    }
    auto& Files=IFileManager::Get();
    const FString Temp=Path+TEXT(".tmp");
    Files.MakeDirectory(*FPaths::GetPath(Path),true);
    if(!FFileHelper::SaveStringToFile(Text,*Temp,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM)) {
        Reason=TEXT("Cannot write ")+FPaths::GetCleanFilename(Temp);return false;
    }
    FStreetTuning ReadBack=Base?*Base:FStreetTuning();
    if(!ReadBack.Load(Temp,Reason)) return false;
    for(const auto& F:StreetSettings) if(ReadBack.*(F.Member)!=this->*(F.Member)) {
        Reason=FString(TEXT("Check failed for "))+F.Key;return false;
    }
    if(!Base&&Files.FileExists(*Path)) {
        const FString Backup=FPaths::ProjectSavedDir()/TEXT("TuningHistory")/
            FString::Printf(TEXT("Defaults-%lld.txt"),FDateTime::UtcNow().GetTicks());
        Files.MakeDirectory(*FPaths::GetPath(Backup),true);
        if(Files.Copy(*Backup,*Path,false)!=COPY_OK) {Reason=TEXT("Cannot back up the previous defaults");return false;}
    }
    if(!Files.Move(*Path,*Temp,true)) {Reason=TEXT("Cannot replace ")+FPaths::GetCleanFilename(Path);return false;}
    return true;
}

bool FTuningMenu::Read()
{
    FStreetTuning Base;
    Message.Reset();
    Error=true;
    if(!Base.Load(DefaultPath,Message)) return false;
    FStreetTuning Next=Base;
    if(FPaths::FileExists(Path)&&!Next.Load(Path,Message)) return false;
    Defaults=Base;
    Draft=Next;
    Error=false;
    return true;
}

float FStreetTuning::Threshold(const FPart& P) const
{
    if(P.RollingDoor()) return ShutterTear;
    if(P.Kind==FPart::Loose&&P.Finish==TEXT("display")) return CaseTear;
    if(P.Glazing()) return GlassBreak;
    if(P.Kind==FPart::Post||P.Kind==FPart::Pier||P.Kind==FPart::Column) return 1.f;
    if(P.Kind==FPart::Timber||(P.Kind==FPart::Loose&&P.TimberStock())) return WoodBreak;
    if(P.Kind==FPart::Road) return AsphaltBreak*(FMath::Min(P.Size.Y,P.Size.Z)>P.Size.X?1.f:.48f);
    if(P.Kind==FPart::Hanging||P.Kind==FPart::Retained||P.FireEscape()||P.ShopSign()||P.Finish==TEXT("wroughtIron")) return AttachmentBreak;
    if(P.Finish==TEXT("cement")||P.Finish==TEXT("jacket")||P.Kind==FPart::Floor||P.ShopInfill()) return ConcreteBreak;
    if(P.Spall()==ESpall::Brick) return BrickBreak;
    if(P.Finish==TEXT("ph_edge")||P.Finish.StartsWith(TEXT("limestone"))) return StoneBreak;
    return PropBreak;
}

float FStreetTuning::ChipThreshold(const FPart& P) const
{
    if(P.Kind==FPart::Timber||(P.Kind==FPart::Loose&&P.TimberStock())) return WoodChip;
    if(P.Glazing()) return GlassBreak;
    if(P.Spall()==ESpall::Brick) return BrickChip;
    if(P.Kind==FPart::Prop&&P.Finish!=TEXT("jacket")) return PropBreak;
    return ConcreteChip;
}

double FStreetTuning::BendScale(const FPart& P) const
{
    if(P.Glazing()) return GlassBend;
    if(P.Spall()==ESpall::Brick) return BrickBend;
    if(P.Finish==TEXT("ph_edge")||P.Finish.StartsWith(TEXT("limestone"))) return StoneBend;
    return P.Finish==TEXT("cement")||P.ShopInfill()?ConcreteBend:1.;
}

double FStreetTuning::BreakingSpeed(const FPart& P) const
{
    const double Strength=P.BreakingSpeed();
    return Strength==DBL_MAX?Strength:Strength*BendScale(P);
}

void FStreet::StartTuning()
{
    auto& Edit=Tuning;
    const bool Test=MenuTest||FParse::Param(FCommandLine::Get(),TEXT("StreetWrite"))||FParse::Param(FCommandLine::Get(),TEXT("StreetRead"));
    Edit.DefaultPath=FPaths::ProjectDir()/TEXT("Tuning/Defaults.txt");
    Edit.Path=FPaths::ProjectSavedDir()/TEXT("StreetTuning.txt");
    FString Profile;
    const bool Custom=FParse::Value(FCommandLine::Get(),TEXT("StreetTuning="),Profile);
    if(Custom) Edit.Path=Profile;
    if(Test) {
        // A menu test changes gravity and bakes defaults across slot
        // changes. Windows can reuse its process number for a later
        // test. Share the sandbox only within this application instance.
        const FString Sandbox=FPaths::ProjectSavedDir()/TEXT("Tests/Tuning")/FApp::GetInstanceId().ToString();
        Edit.Path=Sandbox/TEXT("StreetTuning.txt");
        Edit.DefaultPath=Sandbox/TEXT("Defaults.txt");
        if(!FPaths::FileExists(Edit.DefaultPath)) {
            IFileManager::Get().MakeDirectory(*Sandbox,true);
            FFileHelper::SaveStringToFile(TEXT("# Isolated test defaults\n"),*Edit.DefaultPath);
        }
    }
    if(Edit.Read()&&(!Custom||Test||FPaths::FileExists(Edit.Path))) Tune=Edit.Draft;
    else {
        if(Edit.Message.IsEmpty()) Edit.Message=TEXT("Requested tuning file is missing");
        Edit.Error=true;
        UE_LOG(LogTemp,Warning,TEXT("Tuning rejected. %s. Using built-in settings."),*Edit.Message);
    }
    ApplyTuning();
}

void FStreet::ApplyTuning()
{
    StreetScreen::Apply(Tune);
    auto* Settings=World->GetWorldSettings();
    Settings->bGlobalGravitySet=true;
    Settings->GlobalGravityZ=-Tune.Gravity;
    Settings->WorldGravityZ=Settings->GlobalGravityZ;
    for(auto* G:{&Player,&Rival,&Scout}) {
        G->WeightScale=Tune.MonsterWeight;
        if(G->Body&&G->Mass>0) {
            G->Body->BodyInstance.InertiaTensorScale=V(Tune.SpinInertia);
            G->Body->SetMassOverrideInKg(NAME_None,G->PhysicalMass(),true);
        }
    }
    for(auto& [Hull,Car]:Coachwork)
        Hull->SetMassOverrideInKg(NAME_None,Car.Mass*Tune.VehicleWeight,true);
    for(const TCHAR* TubeName:{FSite::WarmTube,FSite::CoolTube}) if(auto* Glass=Materials.FindRef(FString(TubeName)))
        Glass->SetScalarParameterValue(TEXT("Glow"),Surface(TEXT("lamp"))->K2_GetScalarParameterValue(TEXT("Glow"))*Tune.ShopLight);
    for(int Site=0;Site<Sites.Num();++Site) if(!Sites[Site].Fixtures.IsEmpty()) SoffitLights(Site);
    for(auto& [M,Part]:Parts) if(Part.Kind==FPart::Loose||Part.Kind==FPart::FallingSpan) {
        Part.BendLimit=Tune.BreakingSpeed(Part);
        if(Part.Finish==TEXT("sewerIron")) {
            M->SetMassOverrideInKg(NAME_None,Tune.CoverMass,true);
            Part.ContactMass=Tune.CoverMass;
        }
    }
    if(!Materials.IsEmpty()) {
        auto* Tissue=Asset<UMaterialInterface>(TEXT("/Game/Street/Flesh"));
        for(auto& Entry:Materials) if(Entry.Value&&Entry.Value->Parent==Tissue)
            Entry.Value->SetScalarParameterValue(TEXT("SkinSpecular"),Tune.SkinSpecular);
    }
    if(FleshContact&&Mucus) {
        FleshContact->Restitution=Tune.FleshBounce;
        Mucus->Restitution=FMath::Min(.01f,Tune.FleshBounce);
        FChaosEngineInterface::UpdateMaterial(FleshContact->GetPhysicsMaterial(),FleshContact);
        FChaosEngineInterface::UpdateMaterial(Mucus->GetPhysicsMaterial(),Mucus);
    }
    if(StockContact) {
        StockContact->SleepLinearVelocityThreshold=Tune.StockRest;
        StockContact->SleepAngularVelocityThreshold=Tune.StockTurn;
        StockContact->SleepCounterThreshold=FMath::RoundToInt(Tune.StockDelay);
        FChaosEngineInterface::UpdateMaterial(StockContact->GetPhysicsMaterial(),StockContact);
    }
    for(auto* Material:{RubbleContact.Loose,RubbleContact.Bonded}) if(Material) {
        Material->Friction=Tune.RubbleGrip;
        Material->StaticFriction=Tune.RubbleGrip+.12f;
        Material->Restitution=Tune.RubbleBounce;
        if(Material==RubbleContact.Bonded) {
            Material->SleepAngularVelocityThreshold=Tune.BondedTurn;
            Material->SleepCounterThreshold=FMath::RoundToInt(Tune.BondedDelay);
        }
        FChaosEngineInterface::UpdateMaterial(Material->GetPhysicsMaterial(),Material);
    }
    UE_LOG(LogTemp,Display,TEXT("Street tuning applied %d settings, gravity %.1f, monster weight %.3f, inertia %.3f, brick %.3f, concrete %.3f, vehicle yield %.2f"),
        SettingCount,World->GetGravityZ(),Tune.MonsterWeight,Tune.MonsterInertia,Tune.BrickBreak,Tune.ConcreteBreak,Tune.CarYield);
}

void FStreet::TuningKey(FKey Key)
{
    auto& E=Tuning;
    if(!E.Visible) {E.Visible=true;E.Draft=Tune;E.Confirm=false;return;}
    if(Key==EKeys::Escape||Key==EKeys::P||Key==EKeys::M) {
        if(E.Confirm) E.Confirm=false;
        else E.Visible=false;
        return;
    }
    if(E.Confirm&&Key!=EKeys::Enter) return;
    const auto& F=StreetSettings[E.Row];
    auto& V=E.Draft.*(F.Member);
    if(Key==EKeys::L) {
        if(E.Read()) E.Message=TEXT("Loaded from disk. Press Enter to apply.");
        return;
    }
    if(Key==EKeys::Up) E.Row=(E.Row+SettingCount-1)%SettingCount;
    if(Key==EKeys::Down) E.Row=(E.Row+1)%SettingCount;
    if(Key==EKeys::PageUp) E.Row=StartRow((StartRow(E.Row)+SettingCount-1)%SettingCount);
    if(Key==EKeys::PageDown) E.Row=NextPage(E.Row);
    if(E.Error) return;
    E.Message.Reset();
    if(Key==EKeys::Left||Key==EKeys::Right) {
        const double Next=V+(Key==EKeys::Left?-F.Step:F.Step);
        V=FMath::Clamp(float(FMath::RoundToDouble(Next*100000.)/100000.),F.Low,F.High);
    }
    if(Key==EKeys::BackSpace) V=E.Defaults.*(F.Member);
    if(Key==EKeys::R) E.Draft=E.Defaults;
    if(Key==EKeys::B) {E.Confirm=true;return;}
    if(Key!=EKeys::Enter) return;
    const bool Bake=E.Confirm;
    E.Confirm=false;
    if(Bake) {
        if(!E.Draft.Store(E.DefaultPath,nullptr,E.Message)) return;
        E.Defaults=E.Draft;
    }
    if(!E.Draft.Store(E.Path,&E.Defaults,E.Message)) {
        if(Bake) E.Message=TEXT("Defaults written. Overrides could not be cleared. Check permissions.");
        return;
    }
    Tune=E.Draft;
    ApplyTuning();
    E.Visible=false;
    MenuNotice=Bake?TEXT("DEFAULTS BAKED    /    PREVIOUS COPY IN SAVED / TUNINGHISTORY"):TEXT("TUNING APPLIED    /    SAVED TO ")+FPaths::GetCleanFilename(E.Path);
}

void AStreetHUD::DrawTuning(const FStreet& S)
{
    const auto& E=S.Tuning;
    const auto& Selected=StreetSettings[E.Row];
    const float W=Canvas->SizeX,H=Canvas->SizeY;
    const float U=FMath::Min(W/1440.f,H/810.f),L=(W-1240.f*U)*.5f,T=(H-680.f*U)*.5f;
    const FLinearColor Ink(.006f,.009f,.009f,.96f),Bone(.96f,.899f,.78f),Quiet(.55f,.60f,.57f);
    const FLinearColor Flesh(1,.32f,.14f),Mint(.21f,.9f,.73f);
    auto Write=[&](float X,float Y,const FString& Line,FLinearColor Color,float Size=1.f) {
        Print(Line,Color,L+X*U,T+Y*U,Size*U);
    };
    auto Box=[&](float X,float Y,float Width,float Height,FLinearColor Shade) {
        DrawRect(Shade,L+X*U,T+Y*U,U*Width,U*Height);
    };
    DrawRect(Ink,0,0,W,H);
    Write(0,0,TEXT("TUNING"),Bone,2.52f);
    Write(365,19,Selected.Group,Mint,1.52f);
    Write(1102,26,TEXT("PAUSED"),Mint,1.1f);
    const FLinearColor Line(.57f,.62f,.60f,.27f);
    Box(0,79,1240,1,Line);
    Write(0,103,TEXT("PAGE UP   /   PAGE DOWN"),Quiet,.95f);
    const int First=StartRow(E.Row);
    TArray<int,TInlineAllocator<16>> Pages;
    for(int i=0;i<SettingCount;i++) if(i==0||!SameGroup(i,i-1)) Pages.Add(i);
    const int VisiblePages=FMath::Min(14,Pages.Num());
    const int TopPage=FMath::Clamp(Pages.IndexOfByKey(First)-VisiblePages/2,0,Pages.Num()-VisiblePages);
    for(int i=0;i<VisiblePages;i++) {
        const int Page=Pages[TopPage+i];
        const float Y=140+i*25;
        const bool Active=First==Page;
        if(Active) Box(0,Y-2,4,22,Mint);
        Write(19,Y,StreetSettings[Page].Group,Active?Mint:Quiet,1.f);
    }
    Write(365,103,TEXT("SETTING"),Quiet,.95f);
    Write(813,103,TEXT("EDIT"),Mint,.95f);
    Write(960,103,TEXT("LIVE"),Quiet,.95f);
    Write(1100,103,TEXT("DEFAULT"),Quiet,.95f);
    const int Next=NextPage(First);
    const int Rows=(Next?Next:SettingCount)-First;
    // Keep a full-height line for every glyph, even on the longest page.
    const int Visible=FMath::Min(10,Rows);
    const int Top=FMath::Clamp(E.Row-Visible/2,First,First+Rows-Visible);
    if(Visible<Rows)
        Write(652,103,FString::Printf(TEXT("%d / %d"),E.Row-First+1,Rows),Quiet,.95f);
    for(int i=Top;i<Top+Visible;i++) {
        const auto& F=StreetSettings[i];
        const float Y=145+(i-Top)*34;
        const float Draft=E.Draft.*(F.Member);
        const float Actual=S.Tune.*(F.Member);
        if(i==E.Row) Box(353,Y-6,887,31,FLinearColor(.07f,.26f,.2f,.7f));
        Write(365,Y,F.Name,i==E.Row?Mint:Bone,1.07f);
        Write(813,Y,Number(Draft),Draft==Actual?Mint:Flesh,1.07f);
        Write(960,Y,Number(Actual),Quiet);
        Write(1100,Y,Number(E.Defaults.*(F.Member)),Quiet);
    }
    Box(0,495,1240,1,Line);
    Write(0,516,FString(Selected.Key)+TEXT("     ")+Number(Selected.Low)+TEXT(" - ")+Number(Selected.High),Mint,.99f);
    FString Description=Selected.Description;
    float TextWidth=0,TextHeight=0;
    Measure(Description,TextWidth,TextHeight,.99f*U);
    if(TextWidth>870.f*U) {
        int32 Space=Description.Len();
        while(TextWidth>870.f*U&&Space>0) {
            --Space;
            while(Space>0&&Description[Space]!=TEXT(' ')) --Space;
            Measure(Description.Left(Space),TextWidth,TextHeight,.99f*U);
        }
        if(Space>0) Description[Space]=TEXT('\n');
    }
    Write(365,516,Description,Bone,.99f);
    if(E.Confirm) {
        Write(0,574,TEXT("Make these values the defaults for all streets in this build? This also clears your overrides."),Flesh,1.12f);
        Write(0,622,TEXT("ENTER   Bake and keep a backup             ESC   Cancel"),Bone,1.1f);
    } else {
        Write(0,569,TEXT("UP / DOWN   Select       LEFT / RIGHT   Edit       BACKSPACE   Reset one       R   Reset all       L   Read file"),Bone,1.f);
        Write(0,608,TEXT("ENTER   Save and apply           ESC   Discard           B   Bake defaults"),Mint,1.07f);
        Write(0,652,E.Message.IsEmpty()?TEXT("Overrides     Saved / ")+FPaths::GetCleanFilename(E.Path):E.Message,E.Error?Flesh:Quiet,.96f);
    }
}

