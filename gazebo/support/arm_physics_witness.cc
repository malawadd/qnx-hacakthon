#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForce.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointTransmittedWrench.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>

#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

namespace kic {
using namespace gz::sim;
using namespace std::chrono;
namespace c = gz::sim::components;

struct PhysicsRow {
    std::uint64_t iteration;
    std::int64_t end_ns;
    std::int64_t dt_ns;
    std::uint32_t command_mask;
    std::uint32_t force_mask;
    std::uint32_t wrench_mask;
    std::uint32_t reserved;
    std::array<double, 3> joint_force_cmd;
    std::array<double, 3> joint_force;
    std::array<std::array<double, 3>, 3> wrench_torque;
};
static_assert(sizeof(PhysicsRow) == 160);

struct JointStateRow {
    std::uint64_t iteration;
    std::int64_t end_ns;
    std::uint32_t position_mask;
    std::uint32_t velocity_mask;
    std::array<double, 3> position;
    std::array<double, 3> velocity;
};
static_assert(sizeof(JointStateRow) == 72);

class ArmPhysicsWitness : public System, public ISystemConfigure,
                          public ISystemConfigurePriority, public ISystemPreUpdate,
                          public ISystemPostUpdate {
public:
    ~ArmPhysicsWitness() override
    {
        if (fence >= 0)
            close(fence);
    }

    void Configure(const Entity &entity, const std::shared_ptr<const sdf::Element> &,
                   EntityComponentManager &ecm, EventManager &) override
    {
        const char *path = std::getenv("KIC_PHYSICS_TRACE_FILE");
        if (!path)
            return;
        stream.rdbuf()->pubsetbuf(buffer.data(), buffer.size());
        stream.open(path, std::ios::binary | std::ios::out);
        stream.write("KICPHY01", 8);
        stream.flush();
        flush_each_step = std::getenv("KIC_PHYSICS_FLUSH_EACH_STEP") != nullptr;
        if (const char *state_path = std::getenv("KIC_PHYSICS_STATE_FILE")) {
            state_stream.open(state_path, std::ios::binary | std::ios::out);
            state_stream.write("KICJNT01", 8);
            state_stream.flush();
        }
        if (const char *fence_path = std::getenv("KIC_PHYSICS_POSTUPDATE_FENCE")) {
            fence = open(fence_path, O_RDONLY | O_NONBLOCK);
            if (fence < 0)
                throw std::runtime_error("Could not open the owned PostUpdate step fence.");
        }
        const char *authority_path = std::getenv("KIC_PHYSICS_AUTHORITY_FILE");
        const auto *gravity = ecm.Component<c::Gravity>(entity);
        if (authority_path && gravity) {
            std::ofstream authority(authority_path);
            authority.precision(17);
            const auto vector = gravity->Data();
            authority << "{\"world_gravity_m_s2\":[" << vector.X() << ',' << vector.Y() << ',' << vector.Z()
                      << "],\"world_entity\":" << entity << "}\n";
        }
    }

    PriorityType ConfigurePriority() override { return 1000; }

    void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override
    {
        pending = stream.good() && stream.is_open() && !info.paused && info.dt > Duration::zero();
        if (!pending)
            return;

        row = {};
        row.iteration = info.iterations;
        row.end_ns = duration_cast<nanoseconds>(info.simTime).count();
        row.dt_ns = duration_cast<nanoseconds>(info.dt).count();
        if (arm == kNullEntity)
            arm = ecm.EntityByComponents(c::Model(), c::Name("arm"));
        if (arm == kNullEntity)
            return;
        for (std::size_t index = 0; index < joints.size(); ++index) {
            if (joints[index] == kNullEntity)
                joints[index] = ecm.EntityByComponents(c::Joint(), c::ParentEntity(arm),
                                                      c::Name("JOINT_" + std::to_string(index + 1)));
            const auto *cmd = ecm.Component<c::JointForceCmd>(joints[index]);
            if (cmd && cmd->Data().size() == 1) {
                row.command_mask |= 1u << index;
                row.joint_force_cmd[index] = cmd->Data().front();
            }
        }
    }

    void PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm) override
    {
        if (!pending || row.iteration != info.iterations)
            return;
        pending = false;
        for (std::size_t index = 0; index < joints.size(); ++index) {
            const auto *force = ecm.Component<c::JointForce>(joints[index]);
            if (force && force->Data().size() == 1) {
                row.force_mask |= 1u << index;
                row.joint_force[index] = force->Data().front();
            }
            const auto *wrench = ecm.Component<c::JointTransmittedWrench>(joints[index]);
            if (wrench && wrench->Data().has_torque()) {
                const auto &torque = wrench->Data().torque();
                row.wrench_mask |= 1u << index;
                row.wrench_torque[index] = {torque.x(), torque.y(), torque.z()};
            }
        }
        stream.write(reinterpret_cast<const char *>(&row), sizeof(row));
        if (++rows % 128 == 0 || flush_each_step)
            stream.flush();
        if (state_stream.is_open()) {
            JointStateRow state{};
            state.iteration = row.iteration;
            state.end_ns = row.end_ns;
            for (std::size_t index = 0; index < joints.size(); ++index) {
                const auto *position = ecm.Component<c::JointPosition>(joints[index]);
                const auto *velocity = ecm.Component<c::JointVelocity>(joints[index]);
                if (position && position->Data().size() == 1) {
                    state.position_mask |= 1u << index;
                    state.position[index] = position->Data().front();
                }
                if (velocity && velocity->Data().size() == 1) {
                    state.velocity_mask |= 1u << index;
                    state.velocity[index] = velocity->Data().front();
                }
            }
            state_stream.write(reinterpret_cast<const char *>(&state), sizeof(state));
            if (rows % 128 == 0 || flush_each_step)
                state_stream.flush();
        }
        if (fence >= 0 && row.end_ns > 1000000) {
            if (remaining_batch_steps != 0)
                --remaining_batch_steps;
            else
                wait_for_next_step();
        }
    }

private:
    void wait_for_next_step()
    {
        // The released Harmonic runner executes PostUpdate systems in parallel.
        // Other systems may deliver the measured state while this worker holds
        // the end-of-iteration barrier, before the next sim clock is published.
        pollfd watcher{fence, POLLIN, 0};
        for (;;) {
            const int ready = poll(&watcher, 1, -1);
            if (ready < 0 && errno == EINTR)
                continue;
            if (ready < 0)
                throw std::runtime_error("Could not wait at the physics step fence.");
            char command = 0;
            const auto count = read(fence, &command, 1);
            if (count < 0 && (errno == EINTR || errno == EAGAIN))
                continue;
            if (count == 0 || command == 'Q') {
                close(fence);
                fence = -1;
                return;
            }
            if (count != 1 || (command != 'S' && (command < '1' || command > '3')))
                throw std::runtime_error("Unexpected permit on the owned physics step fence.");
            remaining_batch_steps = command == 'S' ? 0 : command - '1';
            return;
        }
    }

    using Duration = decltype(UpdateInfo::dt);
    std::array<char, 64 * 1024> buffer{};
    std::ofstream stream;
    std::ofstream state_stream;
    Entity arm = kNullEntity;
    std::array<Entity, 3> joints{kNullEntity, kNullEntity, kNullEntity};
    PhysicsRow row{};
    std::uint64_t rows = 0;
    bool pending = false;
    bool flush_each_step = false;
    int fence = -1;
    int remaining_batch_steps = 0;
};
}

GZ_ADD_PLUGIN(kic::ArmPhysicsWitness, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemConfigurePriority, gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
