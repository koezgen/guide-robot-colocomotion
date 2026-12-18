#pragma once
#include "core.hpp"
namespace imu {
// Define the meaning/order/scaling of each component in the exported model
// manifest. Context may include robot speed, body attitude and user/rod geometry.
struct Context { std::array<double,8> x{}; };
struct Prediction { double mean_rad=0,variance_rad2=0;bool in_domain=false; };
struct IReferenceModel {
    virtual ~IReferenceModel()=default;
    // Immutable, preloaded model; no training, file I/O or allocations here.
    virtual Prediction predict(const Context&)const=0;
};
class FixedReference final:public IReferenceModel {
    double angle_;
public:
    explicit FixedReference(double angle):angle_(angle){}
    Prediction predict(const Context&)const override{return {angle_,0,true};}
};
// A model-uncertainty interval is accepted only when it fits WITHIN an externally
// specified allowable interval. High variance cannot enlarge physical limits.
inline bool prediction_fits(const Prediction&p,double lower,double upper,double z=1.96){
    if(!p.in_domain||!std::isfinite(p.mean_rad)||!std::isfinite(p.variance_rad2)||p.variance_rad2<0||lower>upper)return false;
    double radius=z*std::sqrt(p.variance_rad2);
    return p.mean_rad-radius>=lower&&p.mean_rad+radius<=upper;
}
} // namespace imu
