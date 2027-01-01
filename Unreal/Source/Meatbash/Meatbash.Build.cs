using UnrealBuildTool;

public class Meatbash : ModuleRules
{
    public Meatbash(ReadOnlyTargetRules target) : base(target)
    {
        foreach (var file in new[] { "Defaults.txt", "SoftMortar.txt", "StrongMortar.txt" })
            RuntimeDependencies.Add("$(ProjectDir)/Tuning/" + file, StagedFileType.NonUFS);
        RuntimeDependencies.Add("$(ProjectDir)/Content/Street/StormDepth.bin", StagedFileType.UFS);
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
        PrivateDependencyModuleNames.AddRange(new[] { "ChaosCore", "SlateCore" });
        PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "InputCore", "PhysicsCore", "Chaos", "ProceduralMeshComponent", "RenderCore", "RHI", "AudioMixer", "AudioMixerCore", "NonRealtimeAudioRenderer", "SignalProcessing" });
    }
}
