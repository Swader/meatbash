using UnrealBuildTool;

public class MeatbashEditorTarget : TargetRules
{
    public MeatbashEditorTarget(TargetInfo target) : base(target)
    {
        Type = TargetType.Editor;
        DefaultBuildSettings = BuildSettingsVersion.V8;
        IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_9;
        ExtraModuleNames.Add("Meatbash");
    }
}
