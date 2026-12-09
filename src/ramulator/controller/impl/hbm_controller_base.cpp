#include "ramulator/controller/impl/hbm_controller_base.h"

#include <string>

#include "ramulator/base/param.h"
#include "ramulator/controller/refresh/i_refresh_manager.h"
#include "ramulator/controller/rowpolicy/i_row_policy.h"

namespace Ramulator {

void HBMControllerBase::init() {
  init_base();
  RAMULATOR_PARSE_PARAM(m_refpb_act_gate, bool, "refpb_act_gate").default_val(false);
  RAMULATOR_PARSE_PARAM(m_refpb_guard_trefi, int, "refpb_guard_trefi").default_val(8);
  if (m_refpb_guard_trefi > 0 && m_device.m_spec->has_timing("nREFI")) {
    m_refpb_guard_interval = Clk_t(m_refpb_guard_trefi) * m_device.m_spec->get_timing_value("nREFI");
  }
  if (m_device.m_spec->has_timing("nRREFD")) {
    m_diag_nrrefd = m_device.m_spec->get_timing_value("nRREFD");
  }
}

void HBMControllerBase::setup(IFrontEnd* frontend, IMemorySystem* memory_system) {
  setup_base(frontend, memory_system);

  m_stats.add("diag_refpb_issued", s_diag_refpb_issued);
  m_stats.add("diag_refpb_wait_sum", s_diag_refpb_wait_sum);
  m_stats.add("diag_refab_issued", s_diag_refab_issued);
  m_stats.add("diag_refab_wait_sum", s_diag_refab_wait_sum);
  for (int b = 0; b < kDiagWaitBins; b++) {
    m_stats.add("diag_refpb_wait_hist_" + std::to_string(b * kDiagWaitBin), s_diag_refpb_wait_hist[b]);
  }
  m_stats.add("diag_refpb_pending_cycles", s_diag_refpb_pending_cycles);
  m_stats.add("diag_post_refpb_cycles", s_diag_post_refpb_cycles);
  m_stats.add("diag_col_total", s_diag_col_total);
  m_stats.add("diag_col_in_pending", s_diag_col_in_pending);
  m_stats.add("diag_col_in_post", s_diag_col_in_post);
  m_stats.add("diag_act_total", s_diag_act_total);
  m_stats.add("diag_act_in_pending", s_diag_act_in_pending);
  m_stats.add("diag_act_in_post", s_diag_act_in_post);
  m_stats.add("diag_act_gate_blocked_cycles", s_diag_act_gate_blocked_cycles);
  m_stats.add("diag_refpb_guard_cycles", s_diag_refpb_guard_cycles);
  m_stats.add("diag_refpb_max_wait", s_diag_refpb_max_wait);
  m_stats.add("diag_refpb_max_interval", s_diag_refpb_max_interval);
}

void HBMControllerBase::tick() {
  hbm_tick_prologue();
  try_issue_slot(SlotType::ColumnBus);
  try_issue_slot(SlotType::RowBus);
  hbm_tick_epilogue();
}

bool HBMControllerBase::slot_matches(const Request& req, SlotType slot) const {
  const auto& meta = m_device.m_spec->command_meta[req.command];
  return (slot == SlotType::ColumnBus) ? meta.is_column_command : meta.is_row_command;
}

bool HBMControllerBase::refpb_pending() const {
  const auto& meta = m_device.m_spec->command_meta;
  for (const auto& p : m_priority_buffer.buffer) {
    if (meta[p.final_command].is_refreshing && p.addr_vec[m_bank_level] != -1) {
      return true;
    }
  }
  return false;
}

std::vector<int> HBMControllerBase::refpb_bank_key(const AddrVec_t& addr_vec) const {
  return std::vector<int>(addr_vec.begin(), addr_vec.begin() + m_bank_level + 1);
}

Clk_t HBMControllerBase::refpb_last_issue(const AddrVec_t& addr_vec) const {
  auto it = m_refpb_last_issue.find(refpb_bank_key(addr_vec));
  return it == m_refpb_last_issue.end() ? 0 : it->second;  // never refreshed: count from clk 0
}

void HBMControllerBase::hbm_tick_prologue() {
  tick_prologue();
  m_refresh->tick();

  // Starvation guard: any waiting REFpb whose bank has gone m_refpb_guard_interval without one.
  m_refpb_guard_on = false;
  if (m_refpb_guard_interval > 0) {
    const auto& meta = m_device.m_spec->command_meta;
    for (const auto& p : m_priority_buffer.buffer) {
      if (meta[p.final_command].is_refreshing && p.addr_vec[m_bank_level] != -1 &&
          m_clk - refpb_last_issue(p.addr_vec) > m_refpb_guard_interval) {
        m_refpb_guard_on = true;
        s_diag_refpb_guard_cycles++;
        break;
      }
    }
  }

  // Diagnostics (count only): enqueue clock of new priority requests, and this cycle's REFpb state.
  while (m_diag_prio_enq.size() < m_priority_buffer.size()) {
    m_diag_prio_enq.push_back(m_clk);
  }
  if (refpb_pending()) {
    m_diag_state = DiagState::RefpbPending;
    s_diag_refpb_pending_cycles++;
  } else if (m_diag_last_refpb_clk >= 0 && m_clk < m_diag_last_refpb_clk + m_diag_nrrefd) {
    m_diag_state = DiagState::PostRefpb;
    s_diag_post_refpb_cycles++;
  } else {
    m_diag_state = DiagState::None;
  }

  m_rowpolicy->pre_schedule();
  for (auto* p : m_plugins) {
    p->pre_schedule();
  }
}

void HBMControllerBase::hbm_tick_epilogue() {
  m_rowpolicy->post_schedule();
  for (auto* p : m_plugins) {
    p->post_schedule();
  }
}

std::optional<HBMControllerBase::IssuedCommand> HBMControllerBase::try_issue_slot(SlotType slot) {
  Candidate cand;
  if (slot == SlotType::ColumnBus) {
    cand = pick_best_ready_from(m_active_buffer, [&](const Request& req) {
      return slot_matches(req, slot);
    });
  }
  if (!cand.valid) {
    cand = pick_priority_if([&](const Request& req) {
      return slot_matches(req, slot);
    });
  }
  // 2026-12-08 (FlashGPU R2 port): PR #3 (e0f4dfc) gate, carried over from the LPDDR path.
  // Before: no read/write while anything sat in m_priority_buffer, so REFpb blocked the whole
  // channel like REFab. Now a pending refresh blocks only requests it covers (REFab: channel,
  // REFpb: its bank) plus, with refpb_act_gate (2026-12-09: default off) or while the starvation
  // guard is on, row openings beside a pending REFpb.
  const bool act_gate = m_refpb_act_gate || m_refpb_guard_on;
  if (!cand.valid) {
    cand = pick_rw_if([&](const Request& req) {
      return slot_matches(req, slot) && !covered_by_priority(req) &&
             !(act_gate && opens_row_beside_refresh(req));
    });
  }

  // Diagnostics (count only): would a timing-ready row opening have issued here but for the gate?
  // Same buffer and filter as pick_rw_if just ran, minus the gate; get_best_request only re-derives
  // req.command, which every pick does anyway.
  if (!cand.valid && slot == SlotType::RowBus && act_gate && m_diag_state == DiagState::RefpbPending) {
    auto& buffer = m_is_write_mode ? m_write_buffer : m_read_buffer;
    auto it = m_scheduler->get_best_request(buffer, [&](const Request& req) {
      return slot_matches(req, slot) && !would_close_active(req) && !covered_by_priority(req);
    });
    if (it != buffer.end() && m_device.m_spec->command_meta[it->command].is_opening &&
        check_timing(it->command, it->addr_vec)) {
      s_diag_act_gate_blocked_cycles++;
    }
  }

  if (!cand.valid) {
    return std::nullopt;
  }

  int original_cmd = cand.it->command;
  m_rowpolicy->try_upgrade_command(*cand.it);
  if (cand.it->command != original_cmd && !slot_matches(*cand.it, slot)) {
    cand.it->command = original_cmd;
  }

  if (!cand.it->is_stat_updated) {
    update_request_stats(cand.it);
  }

  m_device.issue_command(cand.it->command, cand.it->addr_vec, m_clk);
  IssuedCommand issued{slot, cand.it->command, cand.it->addr_vec, m_clk};

  // Diagnostics (count only).
  {
    const auto& meta = m_device.m_spec->command_meta[cand.it->command];
    if (meta.is_column_command) {
      s_diag_col_total++;
      if (m_diag_state == DiagState::RefpbPending) s_diag_col_in_pending++;
      if (m_diag_state == DiagState::PostRefpb) s_diag_col_in_post++;
    }
    if (meta.is_opening) {
      s_diag_act_total++;
      if (m_diag_state == DiagState::RefpbPending) s_diag_act_in_pending++;
      if (m_diag_state == DiagState::PostRefpb) s_diag_act_in_post++;
    }
    if (cand.buffer == &m_priority_buffer && cand.it->command == cand.it->final_command &&
        !m_diag_prio_enq.empty()) {
      const Clk_t wait = m_clk - m_diag_prio_enq.front();
      m_diag_prio_enq.pop_front();
      if (meta.is_refreshing && cand.it->addr_vec[m_bank_level] != -1) {
        s_diag_refpb_issued++;
        s_diag_refpb_wait_sum += wait;
        s_diag_refpb_wait_hist[std::min<Clk_t>(wait / kDiagWaitBin, kDiagWaitBins - 1)]++;
        s_diag_refpb_max_wait = std::max<size_t>(s_diag_refpb_max_wait, wait);
        m_diag_last_refpb_clk = m_clk;
      } else if (meta.is_refreshing) {
        s_diag_refab_issued++;
        s_diag_refab_wait_sum += wait;
      }
    }
  }

  // Starvation guard bookkeeping (feeds a scheduling decision, not a diagnostic): per-bank REFpb clock.
  {
    const auto& meta = m_device.m_spec->command_meta[cand.it->command];
    if (meta.is_refreshing && cand.it->command == cand.it->final_command &&
        cand.it->addr_vec[m_bank_level] != -1) {
      s_diag_refpb_max_interval =
          std::max<size_t>(s_diag_refpb_max_interval, m_clk - refpb_last_issue(cand.it->addr_vec));
      m_refpb_last_issue[refpb_bank_key(cand.it->addr_vec)] = m_clk;
    }
  }

  m_rowpolicy->on_issue(*cand.it);
  for (auto* p : m_plugins) {
    p->on_issue(*cand.it);
  }

  if (cand.it->command == cand.it->final_command) {
    retire_request(cand.it, *cand.buffer);
  } else if (m_device.m_spec->command_meta[cand.it->command].is_opening) {
    promote_to_active(cand.it, *cand.buffer);
  }

  return issued;
}

}  // namespace Ramulator
