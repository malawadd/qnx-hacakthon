#include <gz/msgs/serialized_map.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>

#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string>

int main()
{
    gz::transport::Node client;
    gz::msgs::SerializedStepMap snapshot;
    bool successful = false;
    if (!client.Request("/world/default/state", 5000, snapshot, successful) || !successful) {
        std::cerr << "Gazebo did not return the original SceneBroadcaster's state snapshot.\n";
        return 1;
    }

    namespace components = gz::sim::components;
    gz::sim::EntityComponentManager copy;
    copy.SetState(snapshot.state());
    const gz::sim::Entity arm = copy.EntityByComponents(components::Model(), components::Name("arm"));
    if (arm == gz::sim::kNullEntity) {
        std::cerr << "The state snapshot does not contain the original arm entity.\n";
        return 1;
    }

    std::array<double, 3> q{};
    std::array<double, 3> v{};
    for (std::size_t index = 0; index < q.size(); ++index) {
        const std::string name = "JOINT_" + std::to_string(index + 1);
        const gz::sim::Entity joint = copy.EntityByComponents(components::Joint(), components::Name(name),
                                                             components::ParentEntity(arm));
        const auto* position = copy.Component<components::JointPosition>(joint);
        const auto* velocity = copy.Component<components::JointVelocity>(joint);
        if (!position || !velocity || position->Data().size() != 1 || velocity->Data().size() != 1
            || !std::isfinite(position->Data().front()) || !std::isfinite(velocity->Data().front())) {
            std::cerr << "Missing finite physical joint state for " << name << '\n';
            return 1;
        }
        q[index] = position->Data().front();
        v[index] = velocity->Data().front();
    }

    const auto& stats = snapshot.stats();
    const std::int64_t tick = stats.sim_time().sec() * 1000000000LL + stats.sim_time().nsec();
    std::cout << std::setprecision(17) << "ARM_PHYSICS_STATE={\"sim_ns\":" << tick
              << ",\"paused\":" << std::boolalpha << stats.paused()
              << ",\"iteration\":" << stats.iterations()
              << ",\"q_rad\":[" << q[0] << ',' << q[1] << ',' << q[2] << ']'
              << ",\"v_rad_s\":[" << v[0] << ',' << v[1] << ',' << v[2] << "]}\n";
}
