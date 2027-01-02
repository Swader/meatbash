#pragma once

#include "CoreMinimal.h"

// Crowd brains. Each pedestrian carries a seeded temperament that decides
// how they answer the monster on first sight or sound, and re-decides when
// it grows, attacks or comes close. The walking, posing and collision code
// in People.cpp stays the body; this is the mind that steers it.

struct FPedestrian;

enum class ECrowdRole : uint8 { Civilian, Police, Military };

// What a person is doing about the threat right now.
enum class ECrowdAct : uint8
{
    Calm,     // has not noticed anything
    Notice,   // "what is that": a short stare before deciding
    Run,      // the existing escape planner
    Duck,     // crouch, cover the head and scream, at cover when there is any
    Freeze,   // paralysed, facing it, trembling
    Attack,   // approach and hit it (kick, stamp, punch, baton)
    Shoot,    // police pistol or military rifle from range
    Seek,     // heading for a cover spot before ducking
    Count
};

enum class ECrowdMove : uint8 { None, Kick, Stamp, Punch, Shove, Baton, Aim, Throw };

enum class ECrowdVoice : uint8
{
    Notice,   // first sight, a puzzled "what is that"
    Taunt,    // aggressor shout before and during an attack
    Scream,   // terror, on breaking into a run or a duck
    Whimper,  // frozen or ducked, sobbing and pleading
    Shove,    // grunt and curse while pushing someone out of cover
    Command,  // police and soldiers: "stop", "get back", orders
    Pain,     // struck, kicked, thrown down
    Count
};

struct FCrowdMind
{
    ECrowdRole Role=ECrowdRole::Civilian;
    ECrowdAct Act=ECrowdAct::Calm;
    ECrowdMove Move=ECrowdMove::None;
    uint8 Size=0;   // monster size class at the last decision, 1..4, 0 before any
    uint8 Flags=0;  // see the bits below
    uint8 Side=0;   // striking leg or arm, 0 left 1 right
    uint8 Shots=0;
    uint8 Spare8=0;
    static constexpr uint8 Selfish=1,Seeded=2,Broken=4,HighVoice=8,Reinforced=16,Struck=32;
    float Nerve=0.f,Flavor=0.f,Timbre=0.f;   // seeded rolls in [0,1)
    float ActTime=0.f,Think=0.f,Shaken=0.f;
    float MoveTime=-1.f,MoveCool=0.f,VoiceCool=0.f;
    float Crouch=0.f,Tremble=0.f,Aim=0.f;
    float Patience=0.f,Spare[5]{};
    int32 Peer=INDEX_NONE;    // shove victim, cover rival or hunted creature
    int32 Cover=INDEX_NONE;   // claimed cover cell
    FVector Goal=FVector::ZeroVector;    // cover spot or approach point
    FVector Target=FVector::ZeroVector;  // world point a strike aims at
    FVector Spare3=FVector::ZeroVector;
    bool Has(uint8 Bit) const { return (Flags&Bit)!=0; }
};

// Per-frame steering the mind hands to the body.
struct FCrowdOrders
{
    bool Steer=false;      // replace the escape route and pace
    FVector Wish=FVector::ZeroVector;
    float Speed=0.f;       // cm/s before the terrain and grip limits
    bool Face=false;       // turn toward the danger at rest
    float Cower=-1.f;      // brace amount, negative keeps the existing reflex
};

// Pose layers, all in the pedestrian's model space (body heights).
// Offset of the hips (squat back and down, trembling), forward lean of the ribs.
FVector CrowdShift(const FPedestrian& H,double Time);
double CrowdPitch(const FPedestrian& H);
void CrowdLeg(const FPedestrian& H,int Side,const FTransform& Frame,FVector& Target);
void CrowdArm(const FPedestrian& H,int Side,const FTransform& Frame,FVector Shoulder,FVector& Lift,FVector& Reach);
