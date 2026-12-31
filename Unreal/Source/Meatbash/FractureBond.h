#pragma once
#include "SupportAudit.h"

// A punch and the loss of a nearby support can open different edges
// on the same mounted prism. Both use the surviving wall geometry.
void ExposeWallCuts(FStreet& Street,TConstArrayView<FPart> Cuts);
void DropUnsupportedSign(FStreet& Street,const FPart& Wall);

// Capture the original frame before a tile sinks to the subgrade or
// a plate is removed. A stale component still identifies its own slot.
struct FDeckCut {
    TWeakObjectPtr<UPrimitiveComponent> Former;
    int32 Slot;
    FTransform Source;
    explicit FDeckCut(UPrimitiveComponent* Surface=nullptr,int32 Item=INDEX_NONE):Slot(Item) {
        if(AttachmentFrame(Surface,Item,Source)) Former=Surface;
    }
    void RetainDeckTreads(FStreet& Street,TConstArrayView<UPrimitiveComponent*> Standing) const;
};

// Keep the adhesive contact on the cut surface. The old object can
// disappear, or its instance can survive below the road as subgrade.
struct FFractureBond {
    V Point,Normal;
    bool Bound=false,WasStuck=false,WasAwaiting=false;

    // Losing the receiver is a release, not a second shot through
    // the opening while the player is still holding the button.
    static void Release(FStreet& Street) {
        Street.Anchor=nullptr;
        Street.Strand.Stuck=false;
        Street.Strand.AwaitRelease=true;
    }

    FFractureBond(const FStreet& Street,UPrimitiveComponent* Surface,int32 Slot=INDEX_NONE) {
        const auto& S=Street.Strand;
        if(!Surface||Street.Anchor!=Surface||(Slot!=INDEX_NONE&&S.Instance!=Slot)) return;
        FTransform Basis;
        if(!AttachmentFrame(Surface,S.Instance,Basis)) return;
        Point=Basis.TransformPosition(Street.Hook);
        Normal=Basis.TransformVectorNoScale(S.ContactNormal);
        WasStuck=S.Stuck;
        WasAwaiting=S.AwaitRelease;
        Bound=true;
    }

    void Transfer(FStreet& Street,const FPart& Old) const {
        TransferIf(Street,[&](const FPart& Piece) {
            return Piece.Site==Old.Site&&Piece.Finish==Old.Finish&&
                (Piece.Kind==Old.Kind||Piece.Kind==FPart::Loose);
        });
    }

    // Opening a building can retire just one instance of a citywide
    // component. Leave a hook on any surviving instance undisturbed.
    template<class Match> void TransferRetired(FStreet& Street,Match Accept) const {
        if(!Bound) return;
        FTransform Basis;
        if(!AttachmentFrame(Street.Anchor,Street.Strand.Instance,Basis)) TransferIf(Street,Accept);
    }

private:
    template<class Match> void TransferIf(FStreet& Street,Match Accept) const {
        if(!Bound) return;
        auto& S=Street.Strand;
        const auto Hit=Street.Trace(Point+Normal*.5,Point-Normal*.5,0.f,Street.Player.Body,Street.Held);
        const auto* Piece=Street.Parts.Find(Hit.GetComponent());
        FTransform Basis;
        if(Hit.IsValidBlockingHit()&&Piece&&Accept(*Piece)&&(Hit.ImpactNormal|Normal)>.98&&
           V::DistSquared(Hit.ImpactPoint,Point)<.25*.25&&AttachmentFrame(Hit.GetComponent(),Hit.Item,Basis)) {
            Street.Anchor=Hit.GetComponent();
            S.Instance=Hit.Item;
            S.Stuck=WasStuck;
            S.AwaitRelease=WasAwaiting;
            Street.Hook=Basis.InverseTransformPosition(Hit.ImpactPoint);
            S.ContactNormal=Basis.InverseTransformVectorNoScale(Hit.ImpactNormal);
            return;
        }
        Release(Street);
    }
};
