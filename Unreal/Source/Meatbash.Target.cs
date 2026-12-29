using UnrealBuildTool;

public class MeatbashTarget : TargetRules
{
    public MeatbashTarget(TargetInfo target) : base(target)
    {
        Type = TargetType.Game;
        DefaultBuildSettings = BuildSettingsVersion.V8;
        IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_9;
        ExtraModuleNames.Add("Meatbash");
    }
}
