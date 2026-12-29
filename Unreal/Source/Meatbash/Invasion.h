#pragma once
#include "CoreMinimal.h"

// Array position gives an organism its permanent identity. A swallowed
// core keeps its direct carrier so that the chain of transfers can be read.
struct FOrganismRecord
{
    FIntPoint Street;
    int32 Carrier=INDEX_NONE;
    float Mass=0;
    uint8 Traits=0,Form=0;
    friend FArchive& operator<<(FArchive& Ar,FOrganismRecord& R) {
        return Ar<<R.Street<<R.Carrier<<R.Mass<<R.Traits<<R.Form;
    }
};
struct FInvasion
{
    static constexpr int Player=0, Witness=1, Saffron=2;
    enum ETrait : uint8 { Intake=1, Guard=2, Spring=4, Decoy=8, Bloom=16, Flight=32 };
    static int City(int X) {return X<-12?-1:X>12?1:0;}
    static const TCHAR* District(int X) {return City(X)<0?TEXT("DRYDOCK"):City(X)>0?TEXT("VESPERS"):TEXT("BELL STREET");}
    static constexpr int Spacing=27, Outpost=9;
    TArray<FOrganismRecord> Population;
    int32 Active=Saffron,Generation=0;
    float Seconds=0;
    int32 SpentLinings=0;
    int32 Linings() const {
        int32 Total=0;
        for(const auto& Core:Population) if(Core.Carrier==Player) Total++;
        return Total-SpentLinings;
    }
    bool Learned(uint8 Trait) const {return (Population[Player].Traits&Trait)!=0;}
    int32 Remaining() const {
        int32 Count=0;
        for(auto& R:Population) Count+=R.Carrier==INDEX_NONE;
        return Count;
    }
    void Seed() {
        FRandomStream Dice(39193);
        Population.SetNum(2847);
        Population[Player].Street={0,0};
        Population[Witness]={{0,0},INDEX_NONE,175,0,2};
        Population[Saffron]={{0,0},INDEX_NONE,120,Intake,3};
        for(int i=3;i<Population.Num();i++) {
            auto& C=Population[i];
            do C.Street={Dice.RandRange(-11,11),Dice.RandRange(-11,11)};
            while(C.Street.SizeSquared()<5);
            int Region=i%3-1;
            if(Region) C.Street={Region*Spacing+Dice.RandRange(-Outpost+1,Outpost-1),Dice.RandRange(-Outpost+1,Outpost-1)};
            C.Mass=Dice.RandRange(45,133);
            C.Form=Dice.RandRange(0,2);
            // Keep at least one route to every trait in the starting city.
            if(i%7==0) C.Traits=1<<Dice.RandRange(1,5);
            if(i==4) {C.Street={2,0};C.Traits=Flight;}
        }
    }
    void Consume(int32 Eater,int32 Victim) {
        auto& A=Population[Eater];
        auto& B=Population[Victim];
        check(A.Carrier<0&&B.Carrier<0&&Eater!=Victim);
        B.Carrier=Eater; A.Traits|=B.Traits;
        if(Eater!=Player) A.Mass+=FMath::Min(12.f,B.Mass);
        B.Mass=0;
    }
    void Distant(FIntPoint Here) {
        FRandomStream Chance(188701+(++Generation));
        TMap<FIntPoint,int32> Occupied;
        for(int i=3;i<Population.Num();i++) {
            auto& R=Population[i];
            if(i==Active||R.Carrier>=0||(Here-R.Street).SizeSquared()<=2) continue;
            const int32 Axis=Chance.RandRange(0,1);
            const int Region=City(R.Street.X);
            const int Center=Axis==0?Region*Spacing:0;
            const int Range=Region?Outpost-1:11;
            R.Street[Axis]=FMath::Clamp(R.Street[Axis]+(Chance.FRand()>.5?1:-1),Center-Range,Center+Range);
            if((Here-R.Street).SizeSquared()<=2) continue;
            int32* Other=Occupied.Find(R.Street);
            if(!Other) {Occupied.Add(R.Street,i);continue;}
            if(Chance.FRand()>.31) continue;
            int32 J=*Other;
            bool Prevails=R.Mass*Chance.FRandRange(.59,1.4)>Population[J].Mass;
            Consume(Prevails?i:J,Prevails?J:i);
            Occupied.Remove(R.Street);
        }
    }
    int32 Nearest(FIntPoint Here) const {
        int32 Pick=Witness,Best=MAX_int32;
        for(int i=3;i<Population.Num();i++) if(Population[i].Carrier<0) {
            int32 D=(Here-Population[i].Street).SizeSquared();
            if(D<Best) {Best=D;Pick=i;}
        }
        return Population[Pick].Carrier<0?Pick:INDEX_NONE;
    }
    friend FArchive& operator<<(FArchive& Ar,FInvasion& Value) {
        return Ar<<Value.Active<<Value.Generation<<Value.Seconds<<Value.Population;
    }
};
