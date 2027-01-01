using UnrealBuildTool;

public class MeatbashTarget : TargetRules
{
    public MeatbashTarget(TargetInfo target) : base(target)
    {
        Type = TargetType.Game;
        DefaultBuildSettings = BuildSettingsVersion.V8;
        IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_9;
        ExtraModuleNames.Add("Meatbash");
        DisablePlugins.Add("TcpMessaging");
        DisablePlugins.Add("UdpMessaging");

        // Keep local Insights files, but never start TraceLog's inbound control socket.
        if (!bIsEngineInstalled)
        {
            BuildEnvironment = TargetBuildEnvironment.Unique;
            GlobalDefinitions.Add("UE_TRACE_ALLOW_TCP_CONTROL=0");
            GlobalDefinitions.Add("UE_TRACE_ALLOW_TCP_TRACING=0");
        }
        else if (target.Platform == UnrealTargetPlatform.Win64 && bEnableTrace)
        {
            ExternalDependencies.Add("../Tools/LocalTrace.ps1");
            PostBuildSteps.Add("pwsh.exe -NoProfile -NonInteractive -File \"$(ProjectDir)/Tools/LocalTrace.ps1\" -Engine \"$(EngineDir)\" -Configuration $(TargetConfiguration)");
        }
    }
}
