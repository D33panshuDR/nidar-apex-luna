#include "rs/app/sysid_change.hpp"

#include <fmt/format.h>

namespace rs::app {

using namespace std::chrono_literals;

void find_param(vehicle::IVehicle& v, std::vector<std::string> names,
                std::function<void(Result<std::pair<std::string, float>>)> cb) {
  for (const auto& n : names) {
    if (const auto it = v.params().values.find(n); it != v.params().values.end()) return cb(*it);
  }
  // ArduPilot does not answer for a name it lacks, so ask for every name at once and take the first answer.
  struct State {
    size_t left;
    std::function<void(Result<std::pair<std::string, float>>)> cb;
  };
  auto s = std::make_shared<State>(names.size(), std::move(cb));
  for (const auto& n : names) {
    v.get_param(n, [s, n](Result<float> r) {
      --s->left;
      if (!s->cb || (!r && s->left > 0)) return;
      auto done = std::exchange(s->cb, nullptr);
      if (r) done(std::pair{n, *r});
      else done(fail(r.error()));
    });
  }
}

namespace {
// Not a refusal: the drone may have done it and answered with its new ID, or restarted before its answer got through.
bool unanswered(const Error& e) {
  return e.code == ErrorCode::kTimeout || e.code == ErrorCode::kCancelled || e.code == ErrorCode::kNoRoute || e.code == ErrorCode::kVehicleUnavailable;
}
}  // namespace

SysidChange::SysidChange(Deps d) : d_(std::move(d)) {}

void SysidChange::start(VehicleId old, uint8_t next, std::string actor, vehicle::Done done) {
  op_ = std::make_shared<Op>();
  op_->old = old;
  op_->next = next;
  op_->actor = std::move(actor);
  op_->done = std::move(done);
  if (d_.heard(old, next)) return finish(ok());  // already renumbered, for example with Mission Planner
  auto* v = d_.find(old);
  if (!v || !v->telemetry()->connected) {
    return finish(fail(ErrorCode::kVehicleUnavailable, "the drone is not connected, and nothing is heard with the new ID on its port"));
  }
  find_param(*v, {"MAV_SYSID", "SYSID_THISMAV"}, [this, mine = current()](Result<std::pair<std::string, float>> r) {
    if (!mine()) return;
    if (!r) return finish(fail(make_error(r.error().code, "cannot read the drone's sysid parameter").caused_by(r.error())));
    op_->param = r->first;
    write();
  });
}

void SysidChange::write() {
  auto* v = d_.find(op_->old);
  if (!v) return finish(fail(ErrorCode::kNotFound, "the drone was removed from the fleet"));
  op_->poll = std::make_unique<PeriodicTimer>(d_.sched, 500ms, [this] {
    if (d_.heard(op_->old, op_->next)) return finish(ok());
    if (d_.sched.now() >= op_->deadline) finish(fail(op_->timeout));
  });
  v->set_param(op_->param, op_->next, op_->actor, [this, mine = current()](Result<float> r) {
    if (!mine()) return;
    if (r) return restart();
    const auto why = make_error(r.error().code, "the drone did not take the new sysid").caused_by(r.error());
    if (!unanswered(r.error())) return finish(fail(why));
    wait(kSwitchTimeout, why);
  });
}

void SysidChange::restart() {
  auto* v = d_.find(op_->old);
  if (!v) return finish(fail(ErrorCode::kNotFound, "the drone was removed from the fleet"));
  vehicle::CommandRequest req{MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, {1}, 1, {}};
  req.ctx.actor = op_->actor;
  v->command_long(std::move(req), [this, mine = current()](const vehicle::CommandOutcome& o) {
    if (!mine()) return;
    // No answer is not a refusal: the autopilot may have restarted before its ACK got through. Waiting settles it.
    if (o.status || unanswered(o.status.error())) {
      return wait(kRestartTimeout,
                  make_error(ErrorCode::kTimeout, fmt::format("the drone was not heard with sysid {} after the restart; the fleet still expects {}. "
                                                              "Power-cycle it and change the ID again",
                                                              op_->next, op_->old.sysid)));
    }
    const auto why = o.status.error();
    auto* x = d_.find(op_->old);
    if (!x) return finish(fail(why));
    // Put the old ID back, or the drone would change at its next power-up without the fleet following.
    x->set_param(op_->param, op_->old.sysid, op_->actor, [this, mine = current(), why](Result<float> r) {
      if (!mine()) return;
      finish(fail(make_error(why.code, r ? "the drone refused to restart; its sysid is unchanged"
                                         : "the drone refused to restart and keeps the new sysid for its next start")
                      .caused_by(why)));
    });
  });
}

void SysidChange::wait(Duration at_most, Error otherwise) {
  op_->deadline = d_.sched.now() + at_most;
  op_->timeout = std::move(otherwise);
}

void SysidChange::finish(Status st) {
  // Keeps the timer alive until its callback, which may be our caller, has returned.
  const std::shared_ptr<Op> op = std::move(op_);
  if (op->poll) {
    op->poll->stop();
    d_.sched.schedule_after(0ms, [op] {});
  }
  if (st) st = d_.adopt(op->old, op->next);
  if (!st) d_.log->warn("sysid change failed", {{"from", std::to_string(op->old.sysid)}, {"to", std::to_string(op->next)}, {"error", st.error().describe()}});
  op->done(std::move(st));
}

namespace {

struct GcsSysidWrite : std::enable_shared_from_this<GcsSysidWrite> {
  struct Written {
    VehicleId id;
    std::string param;
    float old;
  };
  VehicleFinder find;
  std::vector<VehicleId> ids;
  uint8_t next{0};
  std::string actor;
  std::function<Status()> commit;
  vehicle::Done done;
  size_t at{0};
  std::vector<Written> written;

  void step() {
    if (at == ids.size()) {
      auto st = commit();
      if (!st) return undo(std::move(st.error()));
      return done(ok());
    }
    const VehicleId id = ids[at++];
    auto* v = find(id);
    if (!v) return undo(make_error(ErrorCode::kNotFound, "a drone was removed meanwhile"));
    auto self = shared_from_this();
    const std::string callsign = v->config().callsign;
    find_param(*v, {"MAV_GCS_SYSID", "SYSID_MYGCS"}, [self, id, callsign](Result<std::pair<std::string, float>> r) {
      auto* x = self->find(id);
      if (!r || !x) return self->undo(make_error(ErrorCode::kVehicleUnavailable, "cannot read the GCS sysid of " + callsign));
      const auto [param, old] = *r;
      x->set_param(param, self->next, self->actor, [self, id, callsign, param, old](Result<float> s) {
        if (!s) return self->undo(make_error(s.error().code, callsign + " did not take the new GCS sysid").caused_by(s.error()));
        self->written.push_back({id, param, old});
        self->step();
      });
    });
  }

  // Restores one drone after the other, then reports `why`.
  void undo(Error why) {
    if (written.empty()) return done(fail(std::move(why)));
    const auto w = written.back();
    written.pop_back();
    auto* v = find(w.id);
    if (!v) return undo(std::move(why));
    const std::string callsign = v->config().callsign;
    v->set_param(w.param, w.old, actor, [self = shared_from_this(), why, callsign](Result<float> r) mutable {
      if (!r) why.message += fmt::format("; {} could not be set back and still expects the new GCS sysid", callsign);
      self->undo(std::move(why));
    });
  }
};

}  // namespace

void write_gcs_sysid(VehicleFinder find, std::vector<VehicleId> ids, uint8_t next, std::string actor, std::function<Status()> commit,
                     vehicle::Done done) {
  auto op = std::make_shared<GcsSysidWrite>();
  op->find = std::move(find);
  op->ids = std::move(ids);
  op->next = next;
  op->actor = std::move(actor);
  op->commit = std::move(commit);
  op->done = std::move(done);
  op->step();
}

}  // namespace rs::app
