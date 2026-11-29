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
constexpr unsigned cycle_samples=2716,harmonics=4;
constexpr double phase_offset=-0.503244315896681;
constexpr double phase_cos[harmonics]={-1.954219257360915e-08,-1.8908928168578622e-09,-0.21220061058122566,-1.6807764300454906e-08};
constexpr double phase_sin[harmonics]={0.0,-9.616683127040735e-08,0.020900057431728517,-5.561936746005315e-08};
}
