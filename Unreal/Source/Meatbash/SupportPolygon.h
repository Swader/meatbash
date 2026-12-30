#pragma once
#include "Containers/ArrayView.h"
#include "Math/Vector.h"

// Seat positions relative to the load. A vertical reaction is possible
// exactly when a triangle of contacts contains its vertical projection.
// Reject zero-width triangles, including a row of collinear bearings.
inline bool SupportsGravity(TConstArrayView<FVector> Seats)
{
    const int Count=Seats.Num();
    for(int a=0;a<Count-2;++a) for(int b=a+1;b<Count-1;++b) for(int c=b+1;c<Count;++c) {
        const double A=(Seats[a]^Seats[b]).Z,B=(Seats[b]^Seats[c]).Z,C=(Seats[c]^Seats[a]).Z;
        if(FMath::Abs(A+B+C)>1.&&(FMath::Min3(A,B,C)>=0.||FMath::Max3(A,B,C)<=0.)) return true;
    }
    return false;
}
