#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity_plugin_v.pb.h>
#include <gz/msgs/serialized_map.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>

#include <iostream>

int main(int argc, char **argv)
{
    if (argc != 2)
        return 2;
    gz::transport::Node client;
    gz::msgs::SerializedStepMap snapshot;
    bool success = false;
    if (!client.Request("/world/default/state", 3000, snapshot, success) || !success)
        return 3;
    namespace c = gz::sim::components;
    gz::sim::EntityComponentManager state;
    state.SetState(snapshot.state());
    const auto world = state.EntityByComponents(c::World(), c::Name("default"));
    if (world == gz::sim::kNullEntity || !snapshot.stats().paused()
        || snapshot.stats().sim_time().sec() || snapshot.stats().sim_time().nsec())
        return 4;
    gz::msgs::EntityPlugin_V request;
    request.mutable_entity()->set_id(world);
    request.mutable_entity()->set_type(gz::msgs::Entity::WORLD);
    auto *plugin = request.add_plugins();
    plugin->set_filename(argv[1]);
    plugin->set_name("kic::ArmPhysicsWitness");
    gz::msgs::Boolean response;
    const bool replied = client.Request("/world/default/entity/system/add", request, 5000, response, success);
    std::cout << "world=" << world << ", replied=" << replied << ", success=" << success
              << ", accepted=" << response.data() << "\n";
    return replied && success && response.data() ? 0 : 5;
}
