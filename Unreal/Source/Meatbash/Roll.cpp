#include "Simulation.h"

double FCreature::Roll(float Dt,V Travel,bool Pressing,bool Supported,float Wet,const FStreetTuning& Settings,float ReelTime)
{
    const bool Drive=Form==0&&Pressing&&Energy>=4&&!Travel.IsNearlyZero();
    if(!Curl&&!Drive&&!HatchFold) return 0.;
    if(!Curl) {
        LastRotation=Body->GetComponentQuat();
        RollFrame=Hide->GetComponentQuat();
    }
    const FQuat Rotation=Body->GetComponentQuat();
    if(Drive||HatchFold) {
        RollFrame=(Rotation*LastRotation.Inverse()*RollFrame).GetNormalized();
        // Brace the mouth towards the prey while the core spins underneath.
        if(HatchFold&&(Charge>0||Swing>0||Feeding)) {
            RollFrame=FQuat::Slerp(RollFrame,Facing.Rotation().Quaternion(),1.-FMath::Exp(-11.*Dt)).GetNormalized();
        }
    }
    // The trunk and returning ribs pull on the same pair of shoulders.
    // Share the stroke until one finishes. The free side can spend the
    // rest of that step on its own, including a partial final turn.
    const float Stroke=Dt-FMath::Min(.5f*Dt,ReelTime);
    if(Drive) Energy=FMath::Max(0.f,Energy-26.f*Dt);
    Curl=FMath::FInterpConstantTo(Curl,Drive?1.f:HatchFold,Stroke,Drive?CurlRate:UncurlRate);
    LastRotation=Rotation;
    if(!Drive||!Supported||Dt<=0.f) return 0.;
    const double Traction=(1.-Wet*.54)*FMath::Clamp(100./PhysicalMass(),.41,1.38)/Settings.SpinInertia;
    return 7.6*Traction*(Stroke/Dt);
}

FTransform FCreature::Attitude(FTransform Stance)
{
    if(!Curl) return Stance;
    const double Amount=FMath::SmoothStep(.0,1.,double(Curl));
    const FQuat Rotation=FQuat::Slerp(Stance.GetRotation(),RollFrame,Amount).GetNormalized();
    const V Scale=FMath::Lerp(Stance.GetScale3D(),V(Radius()),Amount);
    const V Centre=FMath::Lerp(Stance.TransformPosition(Up),Pos(),Amount);
    return FTransform(Rotation,Centre-Rotation.RotateVector(Up*Scale.Z),Scale);
}
