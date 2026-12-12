#pragma once
#include <array>
namespace sc {
using Axes = std::array<double,3>;
using Vanes = std::array<double,4>; // front, right, rear, left
constexpr double dt = .005;
struct Parameters {
    Axes kp{.02,.02,.01}, ki{0,0,0}, rateFeedback{.005,.005,0};
    Axes stickScale{2,2,2}, plantGain{400,400,400}, damping{.5,.5,.5};
    Vanes servoPole{.90483742,.90483742,.90483742,.90483742};
    Vanes servoNumerator{.09516258,.09516258,.09516258,.09516258};
};
inline double clip(double v, double low=-1, double high=1) {
    return v < low ? low : v > high ? high : v;
}
struct Feedback { double roll=0, pitch=0; Axes rate{}; };
struct Reference { Axes axis; double throttle; };
inline Reference rcCommand(const Parameters& p, const std::array<double,4>& sticks) {
    return {{p.stickScale[0]*clip(sticks[0]), p.stickScale[1]*clip(sticks[1]),
             p.stickScale[2]*clip(sticks[3])}, clip(sticks[2],0,1)};
}
struct Controller {
    Axes integral{};
    Axes step(const Parameters& p, const Reference& ref, const Feedback& state) {
        // 롤·피치는 목표 각도(deg), 요는 목표 회전속도(deg/s)를 추종한다.
        Axes error{ref.axis[0]-state.roll, ref.axis[1]-state.pitch, ref.axis[2]-state.rate[2]};
        Axes output{};
        for (int i=0; i<3; ++i) {
            output[i]=p.kp[i]*error[i]+p.ki[i]*integral[i]-p.rateFeedback[i]*state.rate[i];
            integral[i]+=dt*error[i];
        }
        return output;
    }
};
// 롤은 앞/뒤, 피치는 오른쪽/왼쪽에 반대 방향으로, 요는 네 베인에 같은 부호로 더한다.
inline Vanes mix(const Axes& u, double sideLimit=1.0) {
    return {clip(u[0]+u[2]),clip(u[1]+u[2],-sideLimit,sideLimit),
            clip(-u[0]+u[2]),clip(-u[1]+u[2],-sideLimit,sideLimit)};
}
inline Axes vaneEffect(const Vanes& v) {
    return {.5*(v[0]-v[2]),.5*(v[1]-v[3]),.25*(v[0]+v[2]+v[1]+v[3])};
}
struct Sample {
    Reference reference;
    Feedback feedback;
    Axes control;
    Vanes command, position;
    Axes effect;
};
// PC 시뮬레이션 전용 기체·서보 모델. 보드에서는 IMU 실측값을 사용한다.
struct ClosedLoop {
    Parameters parameters;
    Controller controller;
    Feedback feedback;
    Vanes position{};
    Sample step(const std::array<double,4>& sticks) {
        const auto reference=rcCommand(parameters,sticks);
        const auto control=controller.step(parameters,reference,feedback);
        const auto command=mix(control);
        const auto effect=vaneEffect(position);
        const Sample sample{reference,feedback,control,command,position,effect};
        // Forward Euler: all outputs above use state k. Commit state k+1 below.
        feedback.roll+=dt*feedback.rate[0];
        feedback.pitch+=dt*feedback.rate[1];
        for (int i=0;i<3;++i)
            feedback.rate[i]+=dt*(parameters.plantGain[i]*effect[i]-parameters.damping[i]*feedback.rate[i]);
        for (int i=0;i<4;++i)
            position[i]=parameters.servoPole[i]*position[i]+parameters.servoNumerator[i]*command[i];
        return sample;
    }
};
}
