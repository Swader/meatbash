#pragma once
#include "Simulation.h"

// Keep the same fittings and batch order when a street becomes a
// collection of individual rigid bodies. Coordinates are relative
// to the tank frame, 303 cm above its feet.
enum class ETowerMember { Support,Barrel,Band };

template<class F> void VisitTowerMembers(F Visit)
{
    for(int u:{-1,1}) for(int v:{-1,1})
        Visit(ETowerMember::Support,V(u*104,v*104,-204),V(19,19,198),Rot::ZeroRotator);
    for(int i=0;i<4;i++)
        Visit(ETowerMember::Support,Rot(0,90*i,0).Vector()*104-Up*199,V(272,10,12),Rot(39,90*i+90,0));
    Visit(ETowerMember::Barrel,Up*65,V(349,349,340),Rot::ZeroRotator);
    for(int h:{191,208,280,384,491,533})
        Visit(ETowerMember::Band,Up*(h-303),V(358,358,h==533?14:7),Rot::ZeroRotator);
    Visit(ETowerMember::Band,Up*243,V(311,311,18),Rot::ZeroRotator);
    Visit(ETowerMember::Band,Up*266,V(229,229,32),Rot::ZeroRotator);
    Visit(ETowerMember::Band,Up*292,V(126,126,22),Rot::ZeroRotator);
}
