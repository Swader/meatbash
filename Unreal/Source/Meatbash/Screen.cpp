#include "Screen.h"
#include "Street.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "EngineFontServices.h"
#include "Fonts/FontMeasure.h"
#include "StreetTuning.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "GameFramework/GameUserSettings.h"
#include "HAL/IConsoleManager.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"

namespace
{
bool WindowFromCommandLine()
{
    const TCHAR* Line=FCommandLine::Get();
    int32 Ignored=0;
    FString Res;
    return FParse::Param(Line,TEXT("windowed"))||FParse::Param(Line,TEXT("fullscreen"))||
        FParse::Param(Line,TEXT("RenderOffscreen"))||FParse::Value(Line,TEXT("ResX="),Ignored)||
        FParse::Value(Line,TEXT("ResY="),Ignored)||FParse::Value(Line,TEXT("Res="),Res);
}

void SetCVar(const TCHAR* Name,float Value)
{
    if(auto* Var=IConsoleManager::Get().FindConsoleVariable(Name)) Var->Set(Value,ECVF_SetByGameSetting);
}
}

void StreetScreen::Start()
{
    if(GIsEditor||!FApp::CanEverRender()||!GEngine) return;
#if !WITH_EDITOR
    // Engine diagnostics such as the virtual shadow map overflow notice
    // are for developers. They are logged; a player never sees them.
    GAreScreenMessagesEnabled=false;
#endif
    if(WindowFromCommandLine()) return;
    // Test runs of a packaged build write their 1440 x 810 window into
    // the build's own GameUserSettings.ini. A player always starts in a
    // borderless window at the desktop's native size and aspect.
    auto* Settings=GEngine->GetGameUserSettings();
    if(!Settings) return;
    const FIntPoint Native=Settings->GetDesktopResolution();
    if(Native.X<=0||Native.Y<=0) return;
    if(Settings->GetFullscreenMode()!=EWindowMode::WindowedFullscreen||Settings->GetScreenResolution()!=Native) {
        UE_LOG(LogTemp,Display,TEXT("Display %dx%d mode %d -> native %dx%d borderless"),
            Settings->GetScreenResolution().X,Settings->GetScreenResolution().Y,int(Settings->GetFullscreenMode()),Native.X,Native.Y);
        Settings->SetFullscreenMode(EWindowMode::WindowedFullscreen);
        Settings->SetScreenResolution(Native);
        Settings->ApplyResolutionSettings(false);
        Settings->SaveSettings();
    }
}

void StreetScreen::Apply(const FStreetTuning& Tune)
{
    if(!FApp::CanEverRender()) return;
    // Zero keeps Unreal's display-based choice. Any other value is the
    // 3D resolution per axis, before temporal upscaling.
    SetCVar(TEXT("r.ScreenPercentage"),Tune.RenderScale);
    SetCVar(TEXT("r.Tonemapper.Sharpen"),Tune.Sharpen);
}

FSlateFontInfo StreetScreen::Font(float Scale)
{
    FSlateFontInfo Info=GEngine->GetLargeFont()->GetLegacySlateFontInfo();
    Info.Size*=Scale;
    return Info;
}

void AStreetHUD::Print(const FString& Line,FLinearColor Color,float X,float Y,float Scale)
{
    if(!Canvas||Line.IsEmpty()) return;
    // AHUD::DrawText rasterises the font once at its design size and
    // stretches the glyphs. At 1440 lines that blurs every label.
    FCanvasTextItem Item(FVector2D(X,Y),FText::FromString(Line),StreetScreen::Font(Scale),Color);
    Canvas->DrawItem(Item);
}

void AStreetHUD::Measure(const FString& Line,float& Width,float& Height,float Scale) const
{
    // Measure with the same rasterised font Print draws, so the
    // backing panel fits the glyphs at every display size.
    const TSharedPtr<FSlateFontMeasure> Fonts=FEngineFontServices::IsInitialized()?FEngineFontServices::Get().GetFontMeasure():nullptr;
    if(!Fonts) {GetTextSize(Line,Width,Height,GEngine->GetLargeFont(),Scale);return;}
    const FVector2D Size=Fonts->Measure(Line,StreetScreen::Font(Scale));
    Width=Size.X;
    Height=Size.Y;
}
