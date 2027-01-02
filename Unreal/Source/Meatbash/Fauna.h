#pragma once
#include "CoreMinimal.h"

class UPrimitiveComponent;
struct FStreet;
struct FInputFrame;
struct FMinimalViewInfo;

// Street animals: a pigeon flock on the pavement, mice along the walls and
// kerbs, a cat on a sill and a dog. They are the first prey of the small
// meat ball and the opening of the trailer.
//
// Each animal is an ordinary street part (FPart::Bird for pigeons,
// FPart::Prey for the others) tagged with Site==Tag, so striking, aiming,
// felling, eating and saving all go through the existing paths. This file
// owns their brains, their motion and their poses. Nothing here is
// per-frame allocation: scratch buffers live with each animal.
//
// The opening flock placed by FirstLight is adopted too: the pigeons walk,
// peck, look about and, if the ball lies still long enough, one comes to
// peck at it and is drawn in.
struct FFauna
{
    // FPart::Site of every body driven here. Valid sites are >= 0, and
    // -1000 and below are reserved by the checkpoint.
    static constexpr int32 Tag=-77;

    explicit FFauna(FStreet& InStreet);
    ~FFauna();

    // Shared senses. Anything loud reports itself with Disturb (impacts,
    // crashes, screams, barks). Commotion answers "how loud or fast is it
    // near here": about 1 for a shout or a slammed door a few metres off,
    // more for a crash. It also counts the fast movers sampled each step
    // (the creatures, running people), so people and animals can share it.
    void Disturb(FVector At,double Loudness,double Radius=1800.);
    double Commotion(FVector At,double Radius=1200.,FVector* Source=nullptr) const;

    // The opening bird has left Parts but has not yet joined the player's mass.
    static constexpr uint32 MealTag=0x46415501,OpeningTag=0x46415502;
    // The first witness belongs to this meal, even across a reload.
    int32 FirstWitness=INDEX_NONE;
    bool Stirred=false;
    void SaveOpening(FArchive& Ar,const TMap<UPrimitiveComponent*,int32>& Birds) const;
    bool LoadOpening(FArchive& Ar,int64 PayloadEnd,const TMap<int32,UPrimitiveComponent*>& Birds);
    bool WaitingForMove() const;
    void SaveMeal(FArchive& Ar) const;
    bool LoadMeal(FArchive& Ar,int64 PayloadEnd);
    bool CheckMeal() const;

    // Called once after the city and the save are loaded.
    bool Restored=false;
    void Populate();
    // Called from FStreet::Wildlife every step.
    void Step(float Dt);
    // True for bodies this file drives. The lesson and trial code skip them.
    bool Owns(const UPrimitiveComponent* Body) const;
    // True once when the player has just finished eating an animal of
    // ours. The lesson chain must not advance for a street animal.
    bool Swallowed();

    // Test route (-StreetFauna): a close, directed take of the animals and
    // of a pigeon pecking the still ball. Frames go to Saved/Fauna.
    bool RouteStart(FVector& Start);
    void RouteInput(FInputFrame& I,float Dt);
    bool RouteCamera(FMinimalViewInfo& Out) const;

    struct FImpl;
private:
    TUniquePtr<FImpl> Impl;
};
