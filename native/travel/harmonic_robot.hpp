#pragma once
namespace arm_model {
constexpr double length=0.19;
constexpr double base_x=0.19;
constexpr double base_z=0.0;
constexpr double plane_y=-0.16;
constexpr double gravity=9.81;
constexpr double offset=-0.37026461878466077;
constexpr double amplitude=0.39566900107148795;
constexpr double mass[3]={0.47669673,0.47669673,0.046942};
constexpr double cx[3]={0.0024812434,0.0024812434,-1.552593e-05};
constexpr double cz[3]={-0.07248736,-0.07248736,-0.0660893};
constexpr double iyy[3]={0.003060739,0.003060739,0.00021242};
constexpr double velocity[3]={2.0,2.0,2.0};
constexpr double lower[3]={-3.141592,-3.141592,-3.141592};
constexpr double upper[3]={3.141592,3.141592,3.141592};
constexpr double effort[3]={2.7,2.7,2.7};
}

#define FITTED_HOLD_FORMAT 1
namespace arm_model {
constexpr double alpha=0.0451,beta=1.848,ambient=25.,cap=35.;
constexpr unsigned cycle_samples=3113,harmonics=7;
constexpr double phase_offset=-0.5229254514580135;
constexpr double phase_cos[harmonics]={0.48306464058621235,0.21888527456071416,-0.10474226524079508,0.04870385692002128,-0.016938222809893957,-0.005857687519917339,-0.0053859003662445875};
constexpr double phase_sin[harmonics]={0.0,3.3748599908412014e-07,1.482389366685068e-07,-1.6941070415389563e-06,-2.725620960909516e-06,-1.462953836148229e-06,-6.766627682588216e-07};
}
