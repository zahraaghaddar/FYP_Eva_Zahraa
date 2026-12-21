#pragma once
#include <algorithm>
#include <cmath>
#include "robots/catoms3D/catoms3DRotationEvents.h"

// A native two-phase motion can have a position-only reverse in the rule
// enumerator. Preserve its actual transform to replay the same path exactly.
class ExactRotation : public Catoms3D::Catoms3DRotation {
public:
    explicit ExactRotation(const Catoms3D::Catoms3DRotation&r):Catoms3DRotation(r){}
    void prepare(const Matrix&m){firstRotation=true;step=0;initialMatrix=m;finalMatrixCatom=m*finalMatrixLocal;}
    ExactRotation inverse()const{
        ExactRotation result(*this);
        finalMatrixLocal.inverse(result.finalMatrixLocal);
        std::swap(result.A0C0,result.A1C1);std::swap(result.A0D0,result.A1D1);
        std::swap(result.axe1,result.axe2);result.axe1=-result.axe1;result.axe2=-result.axe2;
        result.angle1=angle2;result.angle2=angle1;
        std::swap(result.conFromP,result.conToP);result.prepare(finalMatrixCatom);
        return result;
    }
    Matrix sample(unsigned index)const{
        if(index==0)return initialMatrix;
        const bool first=index<=unsigned(nbRotationSteps);
        const double angle=first?angle1*index/nbRotationSteps:
            -angle2*(2*nbRotationSteps-index)/nbRotationSteps;
        Matrix rotation,ca,dc,ad;
        rotation.setRotation(angle,first?axe1:axe2);
        const auto c=first?A0C0:A1C1,d=first?A0D0:A1D1;
        ca.setTranslation(-c);dc.setTranslation(-d+c);ad.setTranslation(d);
        return (first?initialMatrix:finalMatrixCatom)*(ad*(rotation*(dc*(rotation*ca))));
    }
    bool retraces(const ExactRotation&reverse)const{
        const unsigned count=2*nbRotationSteps;
        for(unsigned i=0;i<=count;++i){const auto a=sample(i),b=reverse.sample(count-i);
            for(unsigned j=0;j<16;++j)if(std::abs(a.m[j]-b.m[j])>0.001)return false;
        }
        return true;
    }
};
