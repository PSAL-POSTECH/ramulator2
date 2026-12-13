#include "ramulator/base/base.h"
#include "ramulator/controller/controller_base.h"
#include "ramulator/controller/refresh/i_refresh_manager.h"
#include "ramulator/controller/rowpolicy/i_row_policy.h"

namespace Ramulator {

class GenericDDRController : public ControllerBase {
  RAMULATOR_REGISTER_IMPLEMENTATION_DERIVED(IController, GenericDDRController, ControllerBase, "GenericDDR")

 public:
  void init() override {
    init_base();
  }
  void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
    setup_base(frontend, memory_system);
  }
  void tick() override;

 private:
  bool priority_covers_channel() const;
};

// Does a pending priority request cover every address of this channel? Each level below the channel must be
// a wildcard (-1) or have one node only; e.g. REFab {ch, rank, -1, ...} with one rank per channel. A REFsb
// names its bank index, so it never does.
bool GenericDDRController::priority_covers_channel() const {
  const auto& sizes = m_device.m_spec->organization.level_sizes;
  for (const auto& p : m_priority_buffer.buffer) {
    bool all = true;
    for (size_t l = 1; all && l < p.addr_vec.size() && l < sizes.size(); l++) {
      all = p.addr_vec[l] == -1 || sizes[l] == 1;
    }
    if (all) {
      return true;
    }
  }
  return false;
}

void GenericDDRController::tick() {
  // Common bookkeeping: clk advance, req queue stats update, completed reads draining
  tick_prologue();

  // We give refresh requests high priority in the same tick
  m_refresh->tick();

  // Pre-schedule hooks
  m_rowpolicy->pre_schedule();  // e.g., CloseRow policy may inject PREpb here
  for (auto* p : m_plugins) {
    p->pre_schedule();
  }

  // Try to find a candidate request to schedule
  // Priority: active > priority > read/write
  // 1. Try to schedule from active
  Candidate cand = pick_best_ready_from(m_active_buffer, {});

  // 2. If no candidate found, try to schedule from priority
  if (!cand.valid) {
    cand = pick_priority_if();
  }

  // 3. If no candidate found, try to schedule from read/write (with write mode check)
  // 2026-12-13 (FlashGPU R2 port): a pending refresh holds only the requests it covers, as on the
  // HBM/GDDR7 path (56f50d9). Before, nothing read or wrote while anything sat in m_priority_buffer,
  // so a DDR5 REFsb (one bank index in every bank group) would have stopped the whole rank like REFab.
  // No row-opening gate here (JESD79-5 Table 280 asks only for the ACT->REFsb tRRD_L and REFsb->ACT
  // tREFSBRD/tRFCsb spacings, which the DDR5 timing constraints enforce).
  // While a pending request covers the whole channel (REFab with one rank), pick_rw_if() is not called at
  // all, as before: nothing could issue anyway, and pick_rw_if() starts with set_write_mode(), whose
  // read/write hysteresis would otherwise move during the refresh and change the schedule after it
  // (2026-12-14: AllBank BS float 16 MiB moved from copy 1 on, 328,838 -> 329,254, with the plain gate).
  if (!cand.valid && !priority_covers_channel()) {
    cand = pick_rw_if([&](const Request& req) { return !covered_by_priority(req); });
  }

  // We have a valid request to serve this cycle
  if (cand.valid) {
    // Rowpolicy *may* upgrade the command to AutoPrecharge version
    m_rowpolicy->try_upgrade_command(*cand.it);

    if (!cand.it->is_stat_updated) {
      update_request_stats(cand.it);
    }

    // Issue command to DRAM device
    m_device.issue_command(cand.it->command, cand.it->addr_vec, m_clk);

    // Notify row policy and plugins of the issued command
    m_rowpolicy->on_issue(*cand.it);
    for (auto* p : m_plugins) {
      p->on_issue(*cand.it);
    }

    // Advance request
    if (cand.it->command == cand.it->final_command) {
      retire_request(cand.it, *cand.buffer);
    } else if (m_device.m_spec->command_meta[cand.it->command].is_opening) {
      promote_to_active(cand.it, *cand.buffer);
    }
  }

  // Post-schedule hooks
  m_rowpolicy->post_schedule();
  for (auto* p : m_plugins) {
    p->post_schedule();
  }
}

}  // namespace Ramulator
