#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForce.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointTransmittedWrench.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityReset.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>

#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace outage {
using namespace gz::sim;
namespace c = gz::sim::components;
using Triple = std::array<double, 3>;

struct Observation {
    std::uint64_t tick;
    Triple q;
    Triple v;
};
static_assert(sizeof(Observation) == 56);

class ArmGate : public System, public ISystemConfigurePriority, public ISystemPreUpdate {
public:
    ~ArmGate() override
    {
        if (peer >= 0)
            close(peer);
    }

    PriorityType ConfigurePriority() override { return 500; }

    void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override
    {
        if (!initialized)
            configure_joints(ecm);
        if (info.paused)
            return;
        using namespace std::chrono;
        const auto step = duration_cast<nanoseconds>(info.dt).count();
        const auto end = duration_cast<nanoseconds>(info.simTime).count();
        if (step != 1000000 || end != static_cast<std::int64_t>((tick + 1) * step))
            throw std::runtime_error("Unexpected signed-engine step or clock");
        if (tick % 5 == 0 || tick % 5 == 3) {
            if (peer < 0)
                connect_controller();
            Observation state{tick, initial, {}};
            if (tick) {
                for (std::size_t i = 0; i < joints.size(); ++i) {
                    state.q[i] = joint_coordinate<c::JointPosition>(ecm, joints[i]);
                    state.v[i] = joint_coordinate<c::JointVelocity>(ecm, joints[i]);
                }
            }
            write_bytes(&state, sizeof(state));
            read_bytes(&effort, sizeof(effort));
        }
        for (std::size_t i = 0; i < joints.size(); ++i) {
            if (!std::isfinite(effort[i]) || std::abs(effort[i]) > 2.7)
                throw std::runtime_error("Gate received an effort outside the authored joint bound");
            ecm.SetComponentData<c::JointForceCmd>(joints[i], std::vector<double>{effort[i]});
        }
        ++tick;
    }

private:
    template<class Component>
    static double joint_coordinate(const EntityComponentManager &ecm, Entity joint)
    {
        const auto *value = ecm.Component<Component>(joint);
        if (!value || value->Data().size() != 1 || !std::isfinite(value->Data()[0]))
            throw std::runtime_error("Signed physics returned no finite joint coordinate");
        return value->Data()[0];
    }

    void configure_joints(EntityComponentManager &ecm)
    {
        const Entity arm = ecm.EntityByComponents(c::Model(), c::Name("arm"));
        if (arm == kNullEntity)
            throw std::runtime_error("Authored arm was not loaded in the original world");
        for (std::size_t i = 0; i < joints.size(); ++i) {
            const Entity joint = ecm.EntityByComponents(c::Joint(), c::ParentEntity(arm),
                                                       c::Name("JOINT_" + std::to_string(i + 1)));
            if (joint == kNullEntity)
                throw std::runtime_error("Authored actuated joint was not found");
            joints[i] = joint;
            ecm.SetComponentData<c::JointPositionReset>(joint, std::vector<double>{initial[i]});
            ecm.SetComponentData<c::JointVelocityReset>(joint, std::vector<double>{0.});
            ecm.SetComponentData<c::JointPosition>(joint, std::vector<double>{});
            ecm.SetComponentData<c::JointVelocity>(joint, std::vector<double>{});
            ecm.SetComponentData<c::JointForce>(joint, std::vector<double>{});
            ecm.CreateComponent(joint, c::JointTransmittedWrench());
        }
        initialized = true;
    }

    void connect_controller()
    {
        const char *path = std::getenv("KIC_OUTAGE_SYNC_SOCKET");
        sockaddr_un address{};
        if (!path || std::strlen(path) >= sizeof(address.sun_path))
            throw std::runtime_error("Invalid owned controller socket path");
        address.sun_family = AF_UNIX;
        std::memcpy(address.sun_path, path, std::strlen(path) + 1);
        peer = socket(AF_UNIX, SOCK_STREAM, 0);
        if (peer < 0)
            throw std::runtime_error("Cannot create controller socket");
        const timeval timeout{45, 0};
        if (setsockopt(peer, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) ||
            setsockopt(peer, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) ||
            connect(peer, reinterpret_cast<sockaddr *>(&address), sizeof(address)))
            throw std::runtime_error("Cannot connect the owned synchronous controller");
    }

    void write_bytes(const void *buffer, std::size_t size)
    {
        const auto *cursor = static_cast<const char *>(buffer);
        while (size) {
            const auto sent = send(peer, cursor, size, MSG_NOSIGNAL);
            if (sent < 0 && errno == EINTR)
                continue;
            if (sent <= 0)
                throw std::runtime_error("Failed to deliver signed physics observation");
            cursor += sent;
            size -= static_cast<std::size_t>(sent);
        }
    }

    void read_bytes(void *buffer, std::size_t size)
    {
        auto *cursor = static_cast<char *>(buffer);
        while (size) {
            const auto received = recv(peer, cursor, size, 0);
            if (received < 0 && errno == EINTR)
                continue;
            if (received <= 0)
                throw std::runtime_error("Synchronous controller failed to supply effort");
            cursor += received;
            size -= static_cast<std::size_t>(received);
        }
    }

    const Triple initial{-0.6, 0.6, 0.6};
    std::array<Entity, 3> joints{kNullEntity, kNullEntity, kNullEntity};
    Triple effort{};
    std::uint64_t tick = 0;
    bool initialized = false;
    int peer = -1;
};
}

GZ_ADD_PLUGIN(outage::ArmGate, gz::sim::System, gz::sim::ISystemConfigurePriority, gz::sim::ISystemPreUpdate)
