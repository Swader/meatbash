#include "Crowd.h"
#include "CrowdBrain.h"
#include "AudioDevice.h"
#include "Components/AudioComponent.h"
#include "Kismet/GameplayStatics.h"
#include "Misc/PackageName.h"
#include "Sound/SoundWaveProcedural.h"

// People speak an invented language. The monster does not understand
// them, so neither do we: the words carry only tone, urgency and fear.
//
// The voice is a small source-filter synthesiser: a glottal pulse with
// jitter, breath and vibrato through four formant resonators, plus
// filtered noise for fricatives and plosive bursts. The inventory leans on
// v, k, sh, a tapped r and a rounded front vowel, with closed syllables
// ending in -ek, -osh and -um, so it sounds like no real language and not
// like any other game's made-up speech. Recorded clips named
// /Game/Street/voice_<event>_<nn> replace the synthesis when imported.

// Named, not anonymous: a unity build would spill these short names
// (A, E, I, Gap, Render) into the neighbouring files.
namespace CrowdPhonology
{

struct FFormants { float F1,F2,F3; };
// a e i o u schwa ae and the rounded front vowel.
constexpr FFormants Vowels[]={
    {730,1090,2440},{530,1840,2480},{280,2250,2950},{570,840,2410},
    {310,870,2240},{500,1500,2500},{660,1720,2410},{390,1680,2400}};
enum EVowel { A,E,I,O,U,Schwa,Ae,Oe };

enum class EKind : uint8 { Vowel, Nasal, Liquid, Tap, Fricative, Plosive, Breath, Pause };

struct FPhone
{
    EKind Kind=EKind::Pause;
    FFormants F{500,1500,2500};
    float Dur=.1f;        // seconds
    float Voice=1.f;      // voicing amplitude
    float Noise=0.f;      // frication amplitude
    float NoiseHz=4000.f,NoiseBw=1800.f;
    float Pitch=1.f;      // relative to the speaker's base
    float Amp=1.f;
};

struct FResonator
{
    double A=1.,B=0.,C=0.,Y1=0.,Y2=0.;
    void Tune(double Hz,double Bw)
    {
        Hz=FMath::Clamp(Hz,60.,CrowdSpeech::Rate*.45);
        const double R=FMath::Exp(-PI*Bw/CrowdSpeech::Rate);
        C=-R*R;
        B=2.*R*FMath::Cos(2.*PI*Hz/CrowdSpeech::Rate);
        A=1.-B-C;
    }
    double Step(double X)
    {
        const double Y=A*X+B*Y1+C*Y2;
        Y2=Y1;Y1=Y;
        return Y;
    }
};

// Band-pass for noise: the same resonator, but with unit peak gain.
struct FBand
{
    double A=0.,B=0.,C=0.,Y1=0.,Y2=0.;
    void Tune(double Hz,double Bw)
    {
        Hz=FMath::Clamp(Hz,100.,CrowdSpeech::Rate*.46);
        const double R=FMath::Exp(-PI*Bw/CrowdSpeech::Rate);
        C=-R*R;
        B=2.*R*FMath::Cos(2.*PI*Hz/CrowdSpeech::Rate);
        A=(1.-R);
    }
    double Step(double X)
    {
        const double Y=A*X+B*Y1+C*Y2;
        Y2=Y1;Y1=Y;
        return Y;
    }
};

struct FSpeaker
{
    float F0=120.f;      // Hz
    float Scale=1.f;     // vocal tract scale for the formants
    float Breath=.08f;
    float Pace=1.f;      // speech rate
    float Rasp=0.f;
};

FPhone MakeVowel(int Which,float Dur,float Pitch=1.f,float Amp=1.f)
{
    FPhone P;P.Kind=EKind::Vowel;P.F=Vowels[Which];P.Dur=Dur;P.Pitch=Pitch;P.Amp=Amp;
    return P;
}

FPhone MakeConsonant(TCHAR C,float Pitch)
{
    FPhone P;P.Pitch=Pitch;
    switch(C) {
    case 'm': P.Kind=EKind::Nasal;P.F={280,1100,2300};P.Dur=.07f;P.Amp=.55f;break;
    case 'n': P.Kind=EKind::Nasal;P.F={280,1600,2600};P.Dur=.06f;P.Amp=.55f;break;
    case 'l': P.Kind=EKind::Liquid;P.F={360,1100,2700};P.Dur=.06f;P.Amp=.7f;break;
    case 'r': P.Kind=EKind::Tap;P.F={400,1300,1700};P.Dur=.03f;P.Amp=.45f;break;
    case 'v': P.Kind=EKind::Fricative;P.F={300,1300,2400};P.Dur=.07f;P.Voice=.55f;P.Noise=.25f;P.NoiseHz=3800;P.NoiseBw=3500;break;
    case 'z': P.Kind=EKind::Fricative;P.F={300,1600,2600};P.Dur=.08f;P.Voice=.45f;P.Noise=.35f;P.NoiseHz=5200;P.NoiseBw=2000;break;
    case 's': P.Kind=EKind::Fricative;P.F={300,1600,2600};P.Dur=.09f;P.Voice=0.f;P.Noise=.55f;P.NoiseHz=5600;P.NoiseBw=2200;break;
    case 'x': P.Kind=EKind::Fricative;P.F={300,1700,2400};P.Dur=.1f;P.Voice=0.f;P.Noise=.6f;P.NoiseHz=2900;P.NoiseBw=1500;break; // sh
    case 'h': P.Kind=EKind::Breath;P.F={600,1400,2500};P.Dur=.06f;P.Voice=0.f;P.Noise=.3f;P.NoiseHz=1500;P.NoiseBw=3000;break;
    case 'k': P.Kind=EKind::Plosive;P.F={300,1900,2500};P.Dur=.075f;P.Voice=0.f;P.Noise=.7f;P.NoiseHz=2100;P.NoiseBw=900;break;
    case 't': P.Kind=EKind::Plosive;P.F={300,1800,2700};P.Dur=.07f;P.Voice=0.f;P.Noise=.7f;P.NoiseHz=4300;P.NoiseBw=1800;break;
    case 'p': P.Kind=EKind::Plosive;P.F={300,900,2200};P.Dur=.07f;P.Voice=0.f;P.Noise=.5f;P.NoiseHz=900;P.NoiseBw=900;break;
    case 'd': P.Kind=EKind::Plosive;P.F={300,1700,2600};P.Dur=.055f;P.Voice=.5f;P.Noise=.45f;P.NoiseHz=3900;P.NoiseBw=1800;break;
    case 'g': P.Kind=EKind::Plosive;P.F={300,1900,2400};P.Dur=.06f;P.Voice=.5f;P.Noise=.45f;P.NoiseHz=1900;P.NoiseBw=900;break;
    default:  P.Kind=EKind::Pause;P.Dur=.05f;P.Voice=0.f;P.Amp=0.f;break;
    }
    return P;
}

// Syllable shapes of the language. Onsets favour v, k, t, sh and d;
// codas favour k, sh, m and n; a tap r often follows the onset.
const TCHAR* const Onsets[]={TEXT("v"),TEXT("k"),TEXT("t"),TEXT("x"),TEXT("d"),TEXT("g"),TEXT("m"),TEXT("n"),TEXT("l"),TEXT("z"),TEXT("vr"),TEXT("kr"),TEXT("tr"),TEXT("h"),TEXT("")};
const TCHAR* const Codas[]={TEXT(""),TEXT(""),TEXT(""),TEXT("k"),TEXT("x"),TEXT("m"),TEXT("n"),TEXT("l"),TEXT("s")};
const int VowelOdds[]={A,A,O,Oe,Oe,E,U,Schwa,I,Ae};

void Syllable(TArray<FPhone>& Out,FRandomStream& R,float Pitch,float Stress,float Pace,bool Closed)
{
    const TCHAR* On=Onsets[R.RandHelper(UE_ARRAY_COUNT(Onsets))];
    for(const TCHAR* C=On;*C;++C) {
        FPhone P=MakeConsonant(*C,Pitch);
        P.Dur/=Pace;
        Out.Add(P);
    }
    Out.Add(MakeVowel(VowelOdds[R.RandHelper(UE_ARRAY_COUNT(VowelOdds))],(.085f+.07f*Stress+R.FRand()*.03f)/Pace,Pitch,.75f+.25f*Stress));
    if(Closed) {
        const TCHAR* Coda=Codas[R.RandHelper(UE_ARRAY_COUNT(Codas))];
        for(const TCHAR* C=Coda;*C;++C) {
            FPhone P=MakeConsonant(*C,Pitch);
            P.Dur/=Pace;
            Out.Add(P);
        }
    }
}

FPhone Gap(float Seconds) {FPhone P;P.Kind=EKind::Pause;P.Dur=Seconds;P.Voice=0.f;P.Amp=0.f;return P;}

// A short phrase of Words words. Contour maps position 0..1 to pitch.
template<typename FContour>
void Phrase(TArray<FPhone>& Out,FRandomStream& R,int Words,float Pace,float Effort,FContour Contour)
{
    int Total=0;
    TArray<int,TInlineAllocator<8>> Lengths;
    for(int w=0;w<Words;++w) {Lengths.Add(1+R.RandHelper(3));Total+=Lengths.Last();}
    int Index=0;
    for(int w=0;w<Words;++w) {
        for(int s=0;s<Lengths[w];++s,++Index) {
            const float At=Total>1?float(Index)/(Total-1):1.f;
            const float Stress=s==0?Effort:Effort*.55f;
            Syllable(Out,R,Contour(At),Stress,Pace,s==Lengths[w]-1&&R.FRand()<.7f);
        }
        if(w+1<Words) Out.Add(Gap((.05f+R.FRand()*.07f)/Pace));
    }
}

FSpeaker SpeakerFor(float Timbre,bool High)
{
    FSpeaker S;
    // Six base voices per register, then a small continuous spread.
    S.F0=High?FMath::Lerp(185.f,245.f,Timbre):FMath::Lerp(92.f,138.f,Timbre);
    S.Scale=(High?1.16f:1.f)*FMath::Lerp(.95f,1.06f,FMath::Frac(Timbre*7.13f));
    S.Breath=FMath::Lerp(.04f,.16f,FMath::Frac(Timbre*3.71f))+(High?.04f:0.f);
    S.Pace=FMath::Lerp(.9f,1.15f,FMath::Frac(Timbre*5.29f));
    S.Rasp=FMath::Frac(Timbre*11.3f)*.5f;
    return S;
}

struct FRender
{
    float Vibrato=0.f,VibratoHz=5.5f,Jitter=.01f,Shimmer=.03f,Open=.6f,Clip=0.f,Tremolo=0.f,TremoloHz=7.f,Gain=1.f;
};

void Render(TArray<int16>& Out,const TArray<FPhone>& Phones,const FSpeaker& S,const FRender& How,FRandomStream& R)
{
    double Total=0.;
    for(const auto& P:Phones) Total+=P.Dur;
    const int Count=FMath::Max(1,FMath::CeilToInt(Total*CrowdSpeech::Rate))+CrowdSpeech::Rate/20;
    TArray<float> Mix;
    Mix.SetNumZeroed(Count);
    FResonator F[4];
    FBand Fric;
    double Phase=0.,LastFlow=0.,DC=0.,Smooth=0.;
    double Time=0.;
    int Which=0;
    double PhoneStart=0.;
    double CurF1=Phones[0].F.F1,CurF2=Phones[0].F.F2,CurF3=Phones[0].F.F3,CurVoice=0.,CurNoise=0.,CurPitch=Phones[0].Pitch,CurAmp=0.;
    double Drift=0.;
    const double Glide=1.-FMath::Exp(-1./(CrowdSpeech::Rate*.018));  // 18 ms formant glide
    const double Env=1.-FMath::Exp(-1./(CrowdSpeech::Rate*.012));
    const double PitchGlide=1.-FMath::Exp(-1./(CrowdSpeech::Rate*.05));
    for(int n=0;n<Count;++n,Time+=1./CrowdSpeech::Rate) {
        while(Which<Phones.Num()-1&&Time>=PhoneStart+Phones[Which].Dur) {PhoneStart+=Phones[Which].Dur;++Which;}
        const FPhone& P=Phones[FMath::Min(Which,Phones.Num()-1)];
        const bool Ended=Time>=Total;
        const double Local=(Time-PhoneStart)/FMath::Max(1.e-4,double(P.Dur));
        double TargetVoice=Ended?0.:P.Voice*P.Amp,TargetNoise=Ended?0.:P.Noise*P.Amp;
        // A plosive: closure, then a burst that decays into the vowel.
        if(P.Kind==EKind::Plosive) {
            const double Burst=Local<.55?0.:FMath::Exp(-(Local-.55)*9.);
            TargetNoise=P.Noise*Burst;
            TargetVoice=Local<.55?P.Voice*.25:P.Voice*.6;
        }
        if(P.Kind==EKind::Tap) TargetVoice*=.35+.65*FMath::Abs(Local*2.-1.);
        CurVoice+=(TargetVoice-CurVoice)*Env;
        CurNoise+=(TargetNoise-CurNoise)*(P.Kind==EKind::Plosive?.5:Env);
        CurF1+=(P.F.F1*S.Scale-CurF1)*Glide;
        CurF2+=(P.F.F2*S.Scale-CurF2)*Glide;
        CurF3+=(P.F.F3*S.Scale-CurF3)*Glide;
        CurPitch+=(P.Pitch-CurPitch)*PitchGlide;
        if(n%32==0) {
            const double Wide=P.Kind==EKind::Nasal?1.6:1.;
            F[0].Tune(CurF1,90.*Wide);F[1].Tune(CurF2,110.*Wide);F[2].Tune(CurF3,170.);F[3].Tune(3500.*S.Scale,250.);
            Fric.Tune(P.NoiseHz,P.NoiseBw);
            Drift+=(R.FRandRange(-1.f,1.f)-Drift)*.2;
        }
        const double Vib=1.+How.Vibrato*FMath::Sin(2.*PI*How.VibratoHz*Time)+How.Jitter*Drift;
        const double F0=S.F0*CurPitch*Vib;
        Phase+=F0/CrowdSpeech::Rate;
        if(Phase>=1.) Phase-=1.;
        const double Flow=Phase<How.Open?.5-.5*FMath::Cos(2.*PI*Phase/How.Open):0.;
        const double Pulse=(Flow-LastFlow)*(CrowdSpeech::Rate/F0)*.35;
        LastFlow=Flow;
        const double White=R.FRandRange(-1.f,1.f);
        const double Shim=1.+How.Shimmer*Drift;
        const double Breath=White*S.Breath*(.3+Flow)*CurVoice;
        double Source=Pulse*CurVoice*Shim+Breath*1.4;
        if(P.Kind==EKind::Breath) Source+=White*CurNoise*.6;
        double Y=Source;
        for(auto& Stage:F) Y=Stage.Step(Y);
        Y+=Fric.Step(White)*CurNoise*(P.Kind==EKind::Breath?.4:1.8);
        const double Trem=1.+How.Tremolo*FMath::Sin(2.*PI*How.TremoloHz*Time);
        Y*=Trem;
        // A strained throat: fold the peaks back for a harsher edge.
        if(How.Clip>0.) Y=FMath::Lerp(Y,FMath::Tanh(Y*(2.+6.*How.Clip))/(1.+How.Clip),How.Clip);
        DC+=(Y-DC)*.002;
        Smooth+=(Y-DC-Smooth)*.85;
        Mix[n]=float(Smooth);
    }
    float Peak=1.e-6f;
    for(float X:Mix) Peak=FMath::Max(Peak,FMath::Abs(X));
    const float Norm=.85f*How.Gain/Peak;
    const int Fade=CrowdSpeech::Rate/200;
    Out.SetNumUninitialized(Count);
    for(int n=0;n<Count;++n) {
        float Edge=1.f;
        if(n<Fade) Edge=float(n)/Fade;
        if(n>Count-Fade) Edge=float(Count-n)/Fade;
        Out[n]=int16(FMath::Clamp(Mix[n]*Norm*Edge,-1.f,1.f)*32767.f);
    }
}
}

void CrowdSpeech::Speak(TArray<int16>& Out,ECrowdVoice Event,float Timbre,bool High,int Variant)
{
    using namespace CrowdPhonology;
    FRandomStream R(int32(uint32(Timbre*65521.f)*131u+uint32(Event)*7919u+uint32(Variant)*104729u+(High?17u:3u)));
    FSpeaker S=SpeakerFor(Timbre,High);
    FRender How;
    TArray<FPhone> Phones;
    switch(Event) {
    case ECrowdVoice::Notice: {
        // A puzzled hum, then a question rising at the end.
        if(R.FRand()<.6f) {
            FPhone Hum=MakeConsonant('m',.95f);Hum.Dur=.16f;Hum.Amp=.5f;
            Phones.Add(Hum);
            FPhone Rise=MakeVowel(Schwa,.12f,1.25f,.45f);Phones.Add(Rise);
            Phones.Add(Gap(.22f));
        }
        Phrase(Phones,R,1+R.RandHelper(2),S.Pace,.6f,[](float At){return .95f+.5f*FMath::Square(At);});
        How.Gain=.7f;How.Jitter=.008f;
        break;
    }
    case ECrowdVoice::Taunt: {
        S.F0*=1.2f;S.Breath*=.6f;
        Phrase(Phones,R,2+R.RandHelper(2),S.Pace*1.2f,1.f,[](float At){return 1.3f-.4f*At;});
        Phones.Last().Dur*=1.4f;
        How.Open=.45f;How.Clip=.25f+S.Rasp*.3f;How.Gain=1.f;
        break;
    }
    case ECrowdVoice::Scream: {
        S.F0*=High?2.3f:2.9f;S.Breath=.22f;
        const int Which=R.FRand()<.5f?A:(R.FRand()<.5f?Ae:I);
        const float Long=.7f+R.FRand()*.7f;
        FPhone Onset=MakeConsonant('h',1.f);Onset.Dur=.04f;Phones.Add(Onset);
        Phones.Add(MakeVowel(Which,Long*.35f,1.f,1.f));
        Phones.Add(MakeVowel(Which,Long*.4f,1.12f,1.f));
        Phones.Add(MakeVowel(Which,Long*.25f,.82f,.7f));
        if(R.FRand()<.45f) {
            Phones.Add(Gap(.08f));
            Phones.Add(MakeVowel(Which,Long*.3f,1.05f,.9f));
            Phones.Add(MakeVowel(Which,Long*.2f,.78f,.6f));
        }
        How.Vibrato=.035f;How.VibratoHz=6.2f;How.Jitter=.03f;How.Shimmer=.08f;How.Open=.42f;How.Clip=.45f+.3f*S.Rasp;How.Gain=1.f;
        break;
    }
    case ECrowdVoice::Whimper: {
        // Catching breath, a sob, a pleading word or two.
        S.F0*=1.3f;S.Breath=.35f;
        for(int k=0;k<2+R.RandHelper(2);++k) {
            FPhone In=MakeConsonant('h',1.f);In.Dur=.12f;In.Noise=.45f;In.NoiseHz=1300;Phones.Add(In);
            Phones.Add(MakeVowel(R.FRand()<.5f?U:Schwa,.16f+R.FRand()*.08f,1.15f-.1f*k,.6f));
            Phones.Add(Gap(.09f));
        }
        Phrase(Phones,R,1,S.Pace*.85f,.35f,[](float At){return 1.2f-.25f*At;});
        How.Tremolo=.22f;How.TremoloHz=7.5f;How.Jitter=.025f;How.Gain=.55f;
        break;
    }
    case ECrowdVoice::Shove: {
        // A strained grunt and a curse.
        S.F0*=.9f;
        FPhone Grunt=MakeVowel(Schwa,.13f,.9f,1.f);Phones.Add(MakeConsonant('h',1.f));Phones.Add(Grunt);
        Phones.Add(MakeConsonant('n',.85f));
        Phones.Add(Gap(.05f));
        Phrase(Phones,R,1,S.Pace*1.25f,1.f,[](float At){return 1.15f-.35f*At;});
        How.Open=.4f;How.Clip=.35f;How.Gain=.9f;
        break;
    }
    case ECrowdVoice::Command: {
        // Clipped, low and level, falling on the last word.
        S.F0*=.98f;S.Breath*=.5f;
        Phrase(Phones,R,1,S.Pace*1.1f,1.f,[](float){return 1.08f;});
        Phones.Add(Gap(.12f));
        Phrase(Phones,R,1+R.RandHelper(2),S.Pace*1.05f,.9f,[](float At){return 1.05f-.25f*At;});
        How.Open=.42f;How.Clip=.2f;How.Gain=1.f;
        break;
    }
    case ECrowdVoice::Pain:
    default: {
        S.F0*=High?1.7f:2.f;S.Breath=.2f;
        Phones.Add(MakeConsonant('h',1.f));
        Phones.Add(MakeVowel(R.FRand()<.6f?A:Schwa,.14f,1.25f,1.f));
        Phones.Add(MakeVowel(A,.2f+R.FRand()*.12f,.85f,.75f));
        How.Open=.45f;How.Clip=.5f;How.Jitter=.03f;How.Gain=1.f;
        break;
    }
    }
    Render(Out,Phones,S,How,R);
}

void CrowdSpeech::Report(TArray<int16>& Out,bool Rifle,int Variant)
{
    using namespace CrowdPhonology;
    // Supersonic crack, muzzle blast through the chest, and the first
    // reflection from the facades a street-width away.
    FRandomStream R(9173+Variant*31+(Rifle?7:0));
    const int Count=CrowdSpeech::Rate*(Rifle?0.9f:0.75f);
    Out.SetNumUninitialized(Count);
    double Low=0.,Body=0.,Echo=0.;
    TArray<float> Dry;
    Dry.SetNumZeroed(Count);
    for(int n=0;n<Count;++n) {
        const double T=double(n)/CrowdSpeech::Rate;
        const double White=R.FRandRange(-1.f,1.f);
        const double Crack=White*FMath::Exp(-T/(Rifle?.004:.006));
        Low+=(White-Low)*.08;
        const double Blast=Low*4.*FMath::Exp(-T/(Rifle?.045:.06));
        Body=FMath::Sin(2.*PI*(Rifle?70.:95.)*T)*FMath::Exp(-T/.05)*.7;
        Dry[n]=float(Crack*1.2+Blast+Body);
    }
    const int Delay=int(CrowdSpeech::Rate*.055);
    float Peak=1.e-6f;
    for(int n=0;n<Count;++n) {
        Echo=n>=Delay?Dry[n-Delay]*.35:0.;
        const double Tail=n>=Delay*2?Dry[n-Delay*2]*.15:0.;
        Dry[n]=float(Dry[n]+Echo+Tail);
        Peak=FMath::Max(Peak,FMath::Abs(Dry[n]));
    }
    for(int n=0;n<Count;++n) Out[n]=int16(FMath::Clamp(Dry[n]*.9f/Peak,-1.f,1.f)*32767.f);
}

namespace
{
const TCHAR* const VoiceNames[]={TEXT("notice"),TEXT("taunt"),TEXT("scream"),TEXT("whimper"),TEXT("shove"),TEXT("command"),TEXT("pain")};
const float VoicePriority[]={.55f,.7f,1.f,.35f,.65f,.8f,.95f};
const float VoiceVolume[]={.62f,.9f,1.f,.5f,.8f,.95f,.95f};
}

void FStreet::CrowdVoice(FPedestrian& H,ECrowdVoice Event,float Gain)
{
    using namespace CrowdPhonology;
    if(!Brain||Tune.VoiceGain<=0.f||Tune.VoiceLimit<1.f||!World->GetAudioDeviceRaw()||!H.Body) return;
    auto& B=*Brain;
    const int Speaker=int(&H-Crowd.GetData());
    const V At=H.Body->GetComponentLocation()+Up*60.;
    const double Range=V::Dist(At,Camera);
    if(Range>4200.) return;
    if(!B.ClipsLoaded) {
        B.ClipsLoaded=true;
        for(int e=0;e<int(ECrowdVoice::Count);++e) for(int k=1;k<=24;++k) {
            const FString Path=FString::Printf(TEXT("/Game/Street/voice_%s_%02d.voice_%s_%02d"),VoiceNames[e],k,VoiceNames[e],k);
            if(!FPackageName::DoesPackageExist(FString::Printf(TEXT("/Game/Street/voice_%s_%02d"),VoiceNames[e],k))) break;
            if(auto* Clip=LoadObject<USoundWave>(nullptr,*Path)) B.Clips[e].Add(Clip);
        }
    }
    const float Priority=VoicePriority[int(Event)]*float(1.-Range/4200.)*Gain;
    // One voice per person. A scream or a cry of pain cuts off the rest.
    for(int k=B.Lines.Num()-1;k>=0;--k) {
        auto& Line=B.Lines[k];
        if(!Line.Sound.IsValid()) {B.Lines.RemoveAtSwap(k);continue;}
        if(Line.Until<Time) {Line.Sound->Stop();B.Lines.RemoveAtSwap(k);continue;}
        if(Line.Speaker!=Speaker) continue;
        if(Event!=ECrowdVoice::Scream&&Event!=ECrowdVoice::Pain) return;
        Line.Sound->FadeOut(.06f,0.f);
        B.Lines.RemoveAtSwap(k);
    }
    if(B.Lines.Num()>=int(Tune.VoiceLimit)) {
        int Weakest=0;
        for(int k=1;k<B.Lines.Num();++k) if(B.Lines[k].Priority<B.Lines[Weakest].Priority) Weakest=k;
        if(B.Lines[Weakest].Priority>=Priority) {++B.Dropped;return;}
        if(auto* Old=B.Lines[Weakest].Sound.Get()) Old->FadeOut(.08f,0.f);
        B.Lines.RemoveAtSwap(Weakest);
    }
    const auto& M=H.Mind;
    const bool High=M.Has(FCrowdMind::HighVoice);
    // Each person keeps a stable pitch; repeated lines vary.
    const int Variant=(B.Spoken[int(Event)]+Speaker)%4;
    USoundBase* Cue=nullptr;
    float Pitch=1.f,Seconds=1.f;
    auto& Recorded=B.Clips[int(Event)];
    if(!Recorded.IsEmpty()) {
        USoundWave* Clip=Recorded[(Speaker*7+B.Spoken[int(Event)])%Recorded.Num()];
        Cue=Clip;
        Pitch=FMath::Lerp(.9f,1.12f,M.Timbre)*(High?1.04f:.96f);
        Seconds=Clip->Duration/Pitch;
    } else {
        // Quantise the timbre so the bank holds a bounded number of lines.
        const int Voice=FMath::Clamp(int(M.Timbre*12.f),0,11);
        const uint32 Key=(uint32(Voice)<<8)|(uint32(High)<<7)|(uint32(Event)<<3)|uint32(Variant);
        TArray<int16>* Pcm=B.Bank.Find(Key);
        if(!Pcm) {
            Pcm=&B.Bank.Add(Key);
            CrowdSpeech::Speak(*Pcm,Event,(Voice+.5f)/12.f,High,Variant);
        }
        auto* Wave=NewObject<USoundWaveProcedural>();
        Wave->SetSampleRate(CrowdSpeech::Rate);
        Wave->NumChannels=1;
        Wave->Duration=float(Pcm->Num())/CrowdSpeech::Rate;
        Wave->SoundGroup=SOUNDGROUP_Voice;
        Wave->bLooping=false;
        Wave->QueueAudio(reinterpret_cast<const uint8*>(Pcm->GetData()),Pcm->Num()*sizeof(int16));
        Cue=Wave;
        Seconds=Wave->Duration;
    }
    auto* Playing=UGameplayStatics::SpawnSoundAttached(Cue,H.Body,NAME_None,Up*60.,Rot::ZeroRotator,
        EAttachLocation::KeepRelativeOffset,true,VoiceVolume[int(Event)]*Tune.VoiceGain*Gain,Pitch,0.f,Acoustics());
    if(!Playing) return;
    B.Lines.Add({Playing,Time+Seconds+.05f,Priority,Speaker});
    ++B.Spoken[int(Event)];
    if(Review) UE_LOG(LogTemp,Display,TEXT("Crowd voice %.2f id %d %s %.2f s range %.0f heard %d"),
        Time,Speaker,VoiceNames[int(Event)],Seconds,Range,B.Lines.Num());
}
