#include "Simulation.h"
#include "Audio.h"
#include "Fauna.h"
#include "AudioDevice.h"
#include "AudioMixerDevice.h"
#include "AudioMixerPlatformNonRealtime.h"
#include "Components/AudioComponent.h"
#include "Kismet/GameplayStatics.h"
#include "Sound/SoundAttenuation.h"
#include "Sound/SoundWaveProcedural.h"

USoundWave* FStreet::Foley(const FString& Name)
{
    if(!Sounds.Contains(Name)) Sounds.Add(Name,Asset<USoundWave>(TEXT("/Game/Street/")+Name));
    return Sounds[Name];
}

USoundAttenuation* FStreet::Acoustics()
{
    if(!StreetSound) {
        StreetSound=NewObject<USoundAttenuation>(Pawn);
        Pawn->Assets.Add(StreetSound);
        auto& A=StreetSound->Attenuation;
        A.bSpatialize=true;
        A.bAttenuate=true;
        A.AttenuationShapeExtents.X=360;
        A.FalloffDistance=4240;
        A.bEnableOcclusion=true;
        A.OcclusionTraceChannel=ECC_Camera;
        A.OcclusionVolumeAttenuation=.39f;
        A.OcclusionLowPassFilterFrequency=1160;
        A.OcclusionInterpolationTime=.07f;
    }
    return StreetSound;
}

void FStreet::Sound(const FString& Name,V P,float Volume)
{
    // Animals hear the street even when nobody is listening.
    if(Fauna&&Volume>=.3f) Fauna->Disturb(P,FMath::Min(1.5,Volume*.9),900.+900.*FMath::Min(2.,double(Volume)));
    if(!World->GetAudioDeviceRaw()||V::DistSquared(P,Camera)>4800.*4800.) return;
    UGameplayStatics::PlaySoundAtLocation(World,Foley(Name),P,.69f*Volume,FoleyNoise.FRandRange(.88,1.08),0,Acoustics());
}

void FStreet::BreakSound(V At,float Gain)
{
    if(Fauna&&Gain>0.f) Fauna->Disturb(At,FMath::Min(2.,1.+Gain),2400.);
    if(!World->GetAudioDeviceRaw()||Gain<=0.f) return;
    UGameplayStatics::PlaySoundAtLocation(World,Foley(TEXT("land1")),At,Gain,.52f,0.f,Acoustics());
    UGameplayStatics::PlaySoundAtLocation(World,Foley(TEXT("crash1")),At,Gain*.49f,.65f,0.f,Acoustics());
    TailSource=At;
    TailAt=Time+.17f;
    TailGain=Gain;
}

void FStreet::Footfall(V Where,UPrimitiveComponent* Floor,bool Human,float Weight)
{
    if(!Floor||V::DistSquared(Camera,Where)>2350.*2350.) return;
    const auto* Part=Parts.Find(Floor);
    bool Soft=Wet>.45f;
    for(const auto& Wave:Bursts) if(Wave.Depth(Where)>1) Soft=true;
    const bool Loose=Part&&(Part->Kind==FPart::Loose||Part->Kind==FPart::Timber);
    const bool Left=FoleyNoise.FRand()>.5f;
    const TCHAR* Sample=Loose?(Left?TEXT("scrap1"):TEXT("scrap2")):
        Soft?(Left?TEXT("pad1"):TEXT("pad2")):(Left?TEXT("foot1"):TEXT("foot2"));
    Sound(Sample,Where,(Human?.29f:.49f)*Weight);
    if(!Human&&Weight>.59f) Sound(TEXT("land1"),Where,.20f*Weight);
}

namespace {
// Metres squared and cm/s. A free camera orbit must not change the
// pitch. Only the two bodies move relative to the air along this ray.
struct FAirMix {
    float Gain,Pitch;
};
FAirMix AirMix(double Area,V Motion,V Listener,V ToEar,float Level)
{
    const V Ray=ToEar.GetSafeNormal();
    auto WaveSpeed=[&](V Velocity) {
        return 34300.-FMath::Clamp(Velocity|Ray,-8400.,8400.);
    };
    const double Speed=Motion.Size()*.01;
    const double Force=.6125*Speed*Speed*Area;
    const double Load=FMath::SmoothStep(2.4,6.8,Speed)*FMath::Sqrt(Force/(Force+95.));
    const double Timbre=(.86+.44*FMath::SmoothStep(4.,24.,Speed))/(.91+.28*FMath::SmoothStep(.1,4.,Area));
    return {float(.51*Level*Load),float(Timbre*WaveSpeed(Listener)/WaveSpeed(Motion))};
}
}

void FStreet::FAirSound::Fill(int16* Out,int Count)
{
    // One continuous noise source. Remove DC and the narrow hiss
    // above the rushing air. Keep the low flutter as the surface loads.
    for(int k=0;k<Count;k++) {
        const float Sample=2.f*Noise.FRand()-1.f;
        Fast+=.36f*(Sample-Fast);
        Slow+=.061f*(Fast-Slow);
        Drift+=.009f*(Slow-Drift);
        const float Mix=1.27f*(Slow-Drift)+.24f*(Fast-Slow);
        Out[k]=int16(FMath::RoundToInt(FMath::Clamp(Mix,-1.f,1.f)*32767.f));
    }
}

void FStreet::AirSounds()
{
    const V Wind=WindAtStreet();
    const V Listener=Player.Body->GetPhysicsLinearVelocity()-Wind;
    auto Update=[&](FAirSound& Flow,UPrimitiveComponent* Body,double Area) {
        UAudioComponent* Voice=Flow.Voice.Get();
        if(!Body&&!Voice) return;
        const V Ray=Body?Camera-Body->GetComponentLocation():V::ZeroVector;
        const FAirMix Mix=Body&&Ray.SizeSquared()<4600.*4600.?
            AirMix(Area,Body->GetPhysicsLinearVelocity()-Wind,Listener,Ray,Tune.RushGain):FAirMix{0.f,1.f};
        if(Voice&&(!Body||Voice->GetAttachParent()!=Body||Mix.Gain<.004f)) {
            Voice->FadeOut(.065f,0.f);
            Flow.Voice.Reset();
            Voice=nullptr;
        }
        if(!Voice&&Mix.Gain<.012f) return;
        auto* Wave=Voice?CastChecked<USoundWaveProcedural>(Voice->GetSound()):NewObject<USoundWaveProcedural>();
        if(!Voice) {
            Wave->SetSampleRate(24000);
            Wave->NumChannels=1;
            Wave->Duration=INDEFINITELY_LOOPING_DURATION;
        }
        // Keep enough unpitched PCM ahead for a slow collapse frame.
        // Apply live gain and pitch to the voice, outside this queue.
        const int Ahead=Wave->GetAvailableAudioByteCount()/int(sizeof(int16));
        if(Recording()&&(!Voice||Ahead<6400)) {
            UE_LOG(LogTemp,Display,TEXT("Air flow %d %s queue %d gain %.4f pitch %.4f"),
                Frame-48,&Flow==&GlideAir?TEXT("mantle"):&Flow==&SlingAir?TEXT("sling"):TEXT("throw"),Ahead,Mix.Gain,Mix.Pitch);
        }
        if(Ahead<6400) {
            Flow.Buffer.SetNumUninitialized(9600-Ahead,EAllowShrinking::No);
            Flow.Fill(Flow.Buffer.GetData(),Flow.Buffer.Num());
            Wave->QueueAudio(reinterpret_cast<const uint8*>(Flow.Buffer.GetData()),Flow.Buffer.Num()*sizeof(int16));
        }
        if(Voice) {
            Voice->SetVolumeMultiplier(Mix.Gain);
            Voice->SetPitchMultiplier(Mix.Pitch);
        } else {
            Flow.Voice=UGameplayStatics::SpawnSoundAttached(Wave,Body,NAME_None,V::ZeroVector,Rot::ZeroRotator,
                EAttachLocation::KeepRelativeOffset,true,Mix.Gain,Mix.Pitch,0.f,Acoustics());
        }
    };
    Update(GlideAir,Web.Opening>0.f?Player.Body:nullptr,Web.Area);
    const bool Sling=!Counter.Landed&&(Counter.Turning()||Time-Counter.Released<=.78f);
    Update(SlingAir,Sling?Rival.Body:nullptr,Sling?PI*FMath::Square(Rival.Radius()*.01):0.);
    auto* Piece=LaunchedDebris.Get();
    Update(ThrowAir,Piece,Piece?PI*FMath::Square(Piece->Bounds.SphereRadius*.01):0.);
}

bool FStreet::CheckAir()
{
    const V Along(1800.,0.,0.),Still=V::ZeroVector;
    const auto Arrive=AirMix(1.,Along,Still,V::ForwardVector,1.f);
    const auto Leave=AirMix(1.,Along,Still,-V::ForwardVector,1.f);
    const auto Side=AirMix(1.,Along,Still,V::RightVector,1.f);
    const auto Together=AirMix(1.,Along,Along,V::ForwardVector,1.f);
    bool Match=FMath::IsNearlyEqual(Arrive.Pitch/Leave.Pitch,float(36100./32500.),1.e-5f)&&
        Together.Pitch==Side.Pitch&&Together.Pitch==AirMix(1.,Along,Still,Still,1.f).Pitch&&
        Arrive.Gain==Leave.Gain&&Leave.Gain==Side.Gain&&
        Arrive.Gain>AirMix(.25,Along,Still,Still,1.f).Gain&&
        Arrive.Gain>AirMix(1.,Along*.5,Still,Still,1.f).Gain&&
        !AirMix(1.,Still,Along,Along,1.f).Gain&&!AirMix(0.,Along,Still,Still,1.f).Gain&&
        !AirMix(1.,Along,Still,Still,0.f).Gain;
    TArray<int16> Whole,ByFrame;
    Whole.SetNumUninitialized(24000);
    ByFrame.SetNumUninitialized(Whole.Num());
    FAirSound Once(728);
    Once.Fill(Whole.GetData(),Whole.Num());
    int Peak=0;
    for(int Value:Whole) Peak=FMath::Max(Peak,FMath::Abs(Value));
    for(int Hz:{24,60,120}) {
        FAirSound Chunks(728);
        for(int k=0;k<Hz;k++) Chunks.Fill(&ByFrame[k*(24000/Hz)],24000/Hz);
        Match&=ByFrame==Whole;
    }
    UE_LOG(LogTemp,Display,TEXT("Air pass gain %.4f approaching %.4f passing %.4f leaving %.4f peak %d matched %d"),
        Arrive.Gain,Arrive.Pitch,Side.Pitch,Leave.Pitch,Peak,int(Match));
    return Match&&Peak>4096&&Peak<32767;
}

void FStreet::Ambience(float Dt)
{
    if(!World->GetAudioDeviceRaw()) return;
    if(Player.Body) AirSounds();
    if(Frame%8==1) {
        const auto Roof=Trace(Camera,Camera+Up*3400,0,Player.Body);
        Shelter=Roof.bBlockingHit?.29f:1.f;
    }
    float Level=RainIntensity()*Shelter*.27f;
    for(const auto& Wave:Bursts) Level+=FMath::Clamp(Wave.Depth(Camera)*.004f,0.f,.37f);
    RainGain=FMath::FInterpTo(RainGain,FMath::Min(Level,.61f),Dt,4);
    if(!RainBed.IsValid()&&RainGain>.004f) {
        USoundWave* RainLoop=Foley(TEXT("rain1"));
        RainLoop->bLooping=true;
        RainBed=UGameplayStatics::SpawnSound2D(World,RainLoop,RainGain);
    }
    if(auto* Bed=RainBed.Get()) {
        if(RainGain<.002f) {Bed->Stop();RainBed.Reset();}
        else Bed->SetVolumeMultiplier(RainGain);
    }
}

// Capture the master mix in virtual game frames. The offline device does not
// depend on how long Lumen, the PNG writer or the host audio device take.
void FStreet::RecordMix()
{
    auto* Device=World->GetAudioDeviceRaw();
    if(!Device||!Device->IsNonRealtime()) {
        if(Frame==49) UE_LOG(LogTemp,Error,TEXT("Street recording needs an offline mixer"));
        return;
    }
    auto* Mixer=static_cast<Audio::FMixerDevice*>(Device);
    auto* Platform=static_cast<Audio::FMixerPlatformNonRealtime*>(Mixer->GetAudioMixerPlatform());
    if(Frame==49) {
        Platform->SetRenderOnRequestOnly(true);
        Device->StartRecording(nullptr,ReviewSeconds()+.1f);
        return;
    }
    // The automatic offline clock is initialized before -fps is applied.
    // Step the preceding shot only after the engine has updated its sources.
    Platform->RenderAudio(FApp::GetFixedDeltaTime());
    if(Frame<ReviewEnd()) return;
    Platform->SetRenderOnRequestOnly(false);
    float Channels=0,Hz=0,Peak=0;
    const auto& Samples=Device->StopRecording(nullptr,Channels,Hz);
    TArray<int16> PCM;
    PCM.Reserve(Samples.Num());
    for(float Sample:Samples) {
        Peak=FMath::Max(Peak,FMath::Abs(Sample));
        PCM.Add(FMath::RoundToInt(FMath::Clamp(Sample,-1.f,1.f)*32767.f));
    }
    const double Seconds=Samples.Num()/FMath::Max(Channels*Hz,1.f);
    UE_LOG(LogTemp,Display,TEXT("Street mix %.4f seconds, %.0f Hz %.0f channels, peak %.4f"),Seconds,Hz,Channels,Peak);
    if(Peak<.001f||!FMath::IsNearlyEqual(Seconds,double(ReviewSeconds()),.045)) {
        UE_LOG(LogTemp,Error,TEXT("Silent or incomplete master mix"));return;
    }
    TArray<uint8> Bytes;
    SerializeWaveFile(Bytes,reinterpret_cast<uint8*>(PCM.GetData()),PCM.Num()*sizeof(int16),Channels,Hz);
    if(!FFileHelper::SaveArrayToFile(Bytes,*(ReviewFolder()/TEXT("Mix.wav"))))
        UE_LOG(LogTemp,Error,TEXT("Street mix export failed"));
}
