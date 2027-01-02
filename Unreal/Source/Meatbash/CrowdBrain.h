#pragma once

// Private state of the crowd brains. Only Crowd.cpp and CrowdVoice.cpp
// include this; the street holds it through FStreet::Brain.

#include "Simulation.h"

class UAudioComponent;
class USoundWave;

namespace CrowdSpeech
{
// Mono 16-bit PCM at this rate.
constexpr int Rate=24000;
// One utterance of the invented language for a speaker and event. The
// same speaker, event and variant always give the same sound.
void Speak(TArray<int16>& Out,ECrowdVoice Event,float Timbre,bool High,int Variant);
// A pistol or rifle report: crack, body and street slap-back.
void Report(TArray<int16>& Out,bool Rifle,int Variant);
}

struct FCrowdBrain
{
    // The undisturbed first meal ends on movement, even if the
    // player subsequently rolls back to the same patch of road.
    bool Stirred=false,WatchingFlock=false;
    int32 FirstWitness=INDEX_NONE;

    // Test route target.
    int Target=INDEX_NONE;
    float TargetSince=-1.f;

    // Speech currently heard.
    struct FLine
    {
        TWeakObjectPtr<UAudioComponent> Sound;
        float Until=0.f,Priority=0.f;
        int Speaker=INDEX_NONE;
    };
    TArray<FLine> Lines;
    // Synthesised utterances, keyed by voice, event and variant.
    TMap<uint32,TArray<int16>> Bank;
    // Recorded clips /Game/Street/voice_<event>_<nn>, when imported.
    TArray<USoundWave*> Clips[int(ECrowdVoice::Count)];
    bool ClipsLoaded=false;
    int Spoken[int(ECrowdVoice::Count)]{};
    int Dropped=0;

    // Cover cells claimed by the person heading for or holding them.
    TMap<int32,int32> Claims;

    // Soldiers sent in after the monster outgrew the police.
    int Reinforced=0;
    float NextSoldier=0.f;
    float LastHumanWound=-100.f;

    // Reaction counts by size class (1..4) and act, first decision per class.
    int Decided[5][int(ECrowdAct::Count)]{};
    int Shoves=0,Blows=0,Shots=0,Hits=0,Breaks=0;
    // Wall time spent in the brain itself, for the frame-cost report.
    double ThinkSeconds=0.;
    // The part of it spent firing: the trace, the report, the wound.
    double FireSeconds=0.;
    // Bodies each person has already seen, person*64+body.
    TSet<int32> Seen;
    // Cover searches are ring traces; spread them over frames.
    int64 CoverFrame=-1;
    int CoverSearches=0;
};
