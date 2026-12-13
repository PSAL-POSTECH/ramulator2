#include <algorithm>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

#include "ramulator/base/param.h"
#include "ramulator/controller/controller_base.h"
#include "ramulator/controller/refresh/i_refresh_manager.h"
#include "ramulator/dram/node.h"

namespace Ramulator {

// DDR5 same-bank refresh (2026-12-13, FlashGPU R2 port).
//
// JESD79-5 (2020-07) 4.13.3-4.13.4, Table 280-284:
//   - REFsb refreshes one bank index in every bank group of a rank (BankTarget::SameBank); the other banks
//     stay accessible. It is valid only in FGR mode (MR4 OP[4]=1).
//   - tREFIsb = tREFI / (2 * n), n = banks per bank group (0 C <= Tcase <= 85 C). DDR5 16Gb: n = 4, 3.9 us / 8.
//   - Any bank order, but every bank gets one REFsb before any bank gets a second one. Round-robin over the
//     bank indices keeps that rule, as the priority buffer issues in order.
//   - tRFCsb (REFsb -> REFsb / REFab / ACT same bank), tREFSBRD (REFsb -> ACT other bank), tRRD_L (ACT ->
//     REFsb other bank in that bank group) and tFAW (REFsb counts as an ACT) are DDR5 timing constraints.
//   - No periodic REFab is required alongside REFsb (only Automatic ECS mode asks for REFab, 4.36.2).
//
// Every interval cycles, one REFsb per rank to the next bank index. interval defaults to
// nREFI / (2 * banks per bank group); a positive "interval" parameter overrides it.
// The addr_vec is built at send time: GenericDRAM sets the channel id after this manager's init().
//
// Diagnostics (count only, read off the bank nodes' REFsb issue history):
//   refsb_sent / refsb_issued, refsb_wait_sum / refsb_max_wait (enqueue -> issue),
//   refsb_max_interval (largest gap between two REFsb to the same bank of a rank), refsb_max_backlog.
class SameBankRefresh : public IRefreshManager, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IRefreshManager, SameBankRefresh, "SameBank")

 private:
  struct Sent {
    int bank = -1;
    Clk_t clk = -1;
  };
  struct RankState {
    DRAMNode* rank = nullptr;
    std::deque<Sent> outstanding;     // sent, issue not yet seen (FIFO, the priority buffer issues in order)
    std::vector<Clk_t> last_issue;    // per bank index
  };

  ControllerBase* m_ctrl = nullptr;
  int m_cmd_refsb = -1;
  int m_rank_level = -1;
  int m_bank_level = -1;
  int m_banks_per_group = -1;
  int m_interval = 0;
  Clk_t m_next_refresh_cycle = -1;
  int m_next_bank = 0;
  std::vector<RankState> m_ranks;

  size_t s_refsb_sent = 0;
  size_t s_refsb_issued = 0;
  size_t s_refsb_wait_sum = 0;
  size_t s_refsb_max_wait = 0;
  size_t s_refsb_max_interval = 0;
  size_t s_refsb_max_backlog = 0;

  AddrVec_t build_addr_vec(DRAMNode* rank, int bank) const;
  DRAMNode* probe_bank(DRAMNode* rank, int bank) const;
  void observe_issues(RankState& r);
  void init() override;
  void tick() override;
};

AddrVec_t SameBankRefresh::build_addr_vec(DRAMNode* rank, int bank) const {
  AddrVec_t addr_vec(m_ctrl->m_device.m_spec->level_count, -1);
  for (auto* n = rank; n != nullptr; n = n->m_parent_node) {
    addr_vec[n->m_level] = n->m_node_id;
  }
  addr_vec[m_bank_level] = bank;  // bank group stays -1: this bank index in every bank group
  return addr_vec;
}

// Bank `bank` of bank group 0: a REFsb updates the REFsb history of that bank index in every group.
DRAMNode* SameBankRefresh::probe_bank(DRAMNode* rank, int bank) const {
  return rank->m_child_nodes[0]->m_child_nodes[bank].get();
}

void SameBankRefresh::init() {
  m_ctrl = cast_parent<ControllerBase>();
  RAMULATOR_PARSE_PARAM(m_interval, int, "interval").default_val(0);
  const auto& info = *m_ctrl->m_device.m_spec;

  if (!info.has_command("REFsb") || !info.has_level("BankGroup") || !info.has_level("Rank")) {
    throw std::runtime_error("SameBank refresh: needs REFsb and Rank/BankGroup levels (DDR5), got '" +
                             info.standard_name + "'");
  }
  m_cmd_refsb = info.get_command_id("REFsb");
  m_rank_level = info.get_level_id("Rank");
  m_bank_level = info.get_level_id("Bank");
  if (info.get_level_id("BankGroup") != m_rank_level + 1 || m_bank_level != m_rank_level + 2) {
    throw std::runtime_error("SameBank refresh: expects Rank > BankGroup > Bank");
  }
  m_banks_per_group = info.get_level_size("Bank");
  if (m_interval <= 0) {
    m_interval = info.get_timing_value("nREFI") / (2 * m_banks_per_group);
  }
  if (m_interval <= 0) {
    throw std::runtime_error("SameBank refresh: interval must be positive");
  }

  m_ctrl->m_device.m_root->for_each_at_level(m_rank_level, [&](DRAMNode* node) {
    RankState r;
    r.rank = node;
    r.last_issue.assign(m_banks_per_group, -1);
    m_ranks.push_back(std::move(r));
  });
  if (m_ranks.empty()) {
    throw std::runtime_error("SameBank refresh: no rank nodes");
  }
  m_next_refresh_cycle = m_interval;

  m_stats.add("refsb_interval", m_interval);
  m_stats.add("refsb_sent", s_refsb_sent);
  m_stats.add("refsb_issued", s_refsb_issued);
  m_stats.add("refsb_wait_sum", s_refsb_wait_sum);
  m_stats.add("refsb_max_wait", s_refsb_max_wait);
  m_stats.add("refsb_max_interval", s_refsb_max_interval);
  m_stats.add("refsb_max_backlog", s_refsb_max_backlog);
}

void SameBankRefresh::observe_issues(RankState& r) {
  while (!r.outstanding.empty()) {
    const Sent& head = r.outstanding.front();
    const auto& history = probe_bank(r.rank, head.bank)->m_cmd_history[m_cmd_refsb];
    if (history.empty()) {
      throw std::runtime_error("SameBank refresh requires Bank-level REFsb timing history");
    }
    const Clk_t issue_clk = history.front();
    Clk_t& last = r.last_issue[head.bank];
    if (issue_clk < head.clk || issue_clk <= last) {  // not issued yet (the history may still hold the last one)
      return;
    }
    s_refsb_issued++;
    s_refsb_wait_sum += issue_clk - head.clk;
    s_refsb_max_wait = std::max<size_t>(s_refsb_max_wait, issue_clk - head.clk);
    if (last >= 0) {
      s_refsb_max_interval = std::max<size_t>(s_refsb_max_interval, issue_clk - last);
    }
    last = issue_clk;
    r.outstanding.pop_front();
  }
}

void SameBankRefresh::tick() {
  for (auto& r : m_ranks) {
    observe_issues(r);
  }

  if (m_ctrl->m_clk < m_next_refresh_cycle) {
    return;
  }
  for (auto& r : m_ranks) {
    Request req(build_addr_vec(r.rank, m_next_bank), Request::Cmd, m_cmd_refsb);
    if (!m_ctrl->priority_send(req)) {
      throw std::runtime_error("Failed to send same-bank refresh!");
    }
    r.outstanding.push_back({m_next_bank, m_ctrl->m_clk});
    s_refsb_sent++;
    s_refsb_max_backlog = std::max<size_t>(s_refsb_max_backlog, r.outstanding.size());
  }
  m_next_bank = (m_next_bank + 1) % m_banks_per_group;
  m_next_refresh_cycle += m_interval;
}

}  // namespace Ramulator
