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
constexpr unsigned cycle_samples=3023,harmonics=7;
constexpr double phase_offset=-0.5232654152803917;
constexpr double phase_cos[harmonics]={0.48593528220402427,0.2566781696292862,-0.0911028190145954,0.06904187182707848,-0.006518960412517055,0.0027526429172630954,-0.0005741138640945068};
constexpr double phase_sin[harmonics]={0.0,-0.0008404610850473041,0.001655239100518429,-0.0006987138743204966,0.0004342982258370399,-0.000565458202709314,0.000415060524610808};
}
