#include "Simulation.h"

V FStreet::LandingSite() const
{
    const int City=FInvasion::City(FMath::RoundToInt(Player.Pos().X/CityBlockCm));
    return V(City*FInvasion::Spacing*CityBlockCm-561.,0,0);
}

void FStreet::ChooseForm(int Form)
{
    static const TCHAR* Names[]={TEXT("BOULDER"),TEXT("MAW"),TEXT("STRIDER")};
    if(Form==Player.Form||Defeat||Stage>=Leaving) {PendingForm=INDEX_NONE;return;}
    if(!PlaySlot&&!FormsRun) {
        if(Stage!=Hunting||!Invasion.Learned(FInvasion::Intake)) {
            Announce(TEXT("TAKE SAFFRON'S CORE TO CHANGE FORM"));
            return;
        }
        // Each directly captured core has one lining. It can build a new
        // body once. The identity and all learned actions stay in the host.
        if(Invasion.Linings()<=0) {
            Announce(TEXT("NO LININGS LEFT     /     TAKE ANOTHER CORE"));
            return;
        }
        const V Delta=LandingSite()-Player.Pos();
        if(Delta.Size2D()>675.||FMath::Abs(Delta.Z)>Player.Radius()+148.) {
            const double Turn=FMath::FindDeltaAngleDegrees(View.Yaw,Delta.Rotation().Yaw);
            Announce(FString::Printf(TEXT("RETURN TO THE LANDING SITE     /     %.0f m    %s"),
                Delta.Size2D()*.01,FMath::Abs(Turn)<14?TEXT("AHEAD"):Turn>0?TEXT("RIGHT"):TEXT("LEFT")));
            PendingForm=INDEX_NONE;
            return;
        }
        if(Held||Player.Trapped||Player.Squeeze>0||Player.Swing>0||Player.Stun>0||Player.Charge>0||Player.Curl>0) {
            PendingForm=INDEX_NONE;
            Announce(TEXT("PUT DOWN DEBRIS AND COME TO REST FIRST"));
            return;
        }
        const float Price=FMath::CeilToFloat(.22f*Player.Mass);
        if(Player.Mass<Price+8.f) {
            Announce(TEXT("TOO LITTLE MASS     /     FEED FIRST"));
            return;
        }
        if(PendingForm!=Form||Time>FormUntil||Price!=QuotedLoss) {
            PendingForm=Form;
            QuotedLoss=Price;
            Announce(FString::Printf(TEXT("%s    /    SPEND ONE CORE LINING AND SHED %.0f KG    /    PRESS %d AGAIN"),Names[Form],Price,Form+1));
            NoticeTime=4.5f;
            FormUntil=Time+NoticeTime;
            return;
        }
        PendingForm=INDEX_NONE;
        Invasion.SpentLinings++;
        const float LostKg=Player.Cut(Price);
        const double R=Player.Radius();
        V Flow=Player.Body->GetPhysicsLinearVelocity();
        for(int i=0;i<5;i++) {
            const V Out=Player.Facing.RotateAngleAxis(i*72.,Up);
            FPart Strip;
            Strip.Kind=FPart::Meat;
            Strip.Finish=i%2?TEXT("cut"):TEXT("sinew");
            Strip.Size=V(.65,.39,.45)*R;
            Strip.Center=Player.Pos()+(Out*1.42+Up*.44)*R;
            Strip.Angle=Out.Rotation();
            Strip.Food=LostKg/5.f;
            Add(Strip,Flow+Out*426.+Up*246.,Random.VRand()*6.);
        }
        Player.FitCore(FleshContact,Mucus);
        Player.Stun=.48f;
        Player.Load=1.f;
        Player.RecoilRate-=Up*R*4.8;
        Player.Tissue.Strike(Up*1.65,-Up,17.);
        Splatter(Player.Pos(),Up*580);
        Shake=.22f;
        Sound(TEXT("rip1"),Player.Pos(),1.f);
        Dirty=true;
        UE_LOG(LogTemp,Display,TEXT("Reformed as %s, shed %.1f kg. %d core linings remain"),Names[Form],LostKg,Invasion.Linings());
    }
    Web.Fold();
    Player.Form=Form;
    FormBody(Player);
    Announce(Names[Form]);
}
