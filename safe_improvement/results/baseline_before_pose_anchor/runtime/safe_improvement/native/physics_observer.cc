// Copyright 2026 stella星. Apache-2.0.
// Read-only physics observer: no pose, velocity, gravity, mask or actuator writes.
#include <chrono>
#include <set>
#include <vector>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/contacts.pb.h>

namespace navlab {
class PhysicsObserver : public gz::sim::System,
    public gz::sim::ISystemPreUpdate, public gz::sim::ISystemPostUpdate {
  gz::transport::Node node;
  gz::transport::Node::Publisher pub=node.Advertise<gz::msgs::Contacts>("/navlab/physics_contacts");
  std::vector<gz::sim::Entity> collisions;
  gz::msgs::Contacts accumulated;
  std::set<std::pair<uint64_t,uint64_t>> seen;
  std::chrono::steady_clock::duration last{};
 public:
  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm) override {
    if (!collisions.empty()) return;
    ecm.Each<gz::sim::components::Collision>([&](const gz::sim::Entity &entity, gz::sim::components::Collision *) {
      auto name=gz::sim::scopedName(entity,ecm,"::",false);
      if (name.find("trace_diffbot::")!=std::string::npos) collisions.push_back(entity);
      return true;
    });
    for (auto entity:collisions)
      if (!ecm.Component<gz::sim::components::ContactSensorData>(entity))
        ecm.CreateComponent(entity,gz::sim::components::ContactSensorData());
  }
  void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || collisions.empty()) return;
    for (auto entity:collisions) {
      auto data=ecm.Component<gz::sim::components::ContactSensorData>(entity);
      if (!data) return;  // Missing component must not emit a healthy heartbeat.
      for (const auto &contact:data->Data().contact()) {
        const auto key=std::make_pair(contact.collision1().id(),contact.collision2().id());
        // Retain every pair seen in the 20ms window, without duplicating support contacts.
        if (seen.insert(key).second) *accumulated.add_contact()=contact;
      }
    }
    if (info.simTime-last<std::chrono::milliseconds(20)) return;
    const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    accumulated.mutable_header()->mutable_stamp()->set_sec(ns/1000000000);
    accumulated.mutable_header()->mutable_stamp()->set_nsec(ns%1000000000);
    auto frame=accumulated.mutable_header()->add_data();
    frame->set_key("frame_id");frame->add_value("navlab_physics_contacts:"+std::to_string(collisions.size()));
    pub.Publish(accumulated);accumulated.Clear();seen.clear();last=info.simTime;
  }
};
}
GZ_ADD_PLUGIN(navlab::PhysicsObserver,gz::sim::System,gz::sim::ISystemPreUpdate,gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(navlab::PhysicsObserver,"navlab::PhysicsObserver")
