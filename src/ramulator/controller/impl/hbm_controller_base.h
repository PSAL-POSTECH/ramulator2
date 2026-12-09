#ifndef RAMULATOR_CONTROLLER_IMPL_HBM_CONTROLLER_BASE_H
#define RAMULATOR_CONTROLLER_IMPL_HBM_CONTROLLER_BASE_H

#include <array>
#include <deque>
#include <map>
#include <optional>
#include <vector>

#include "ramulator/controller/controller_base.h"

namespace Ramulator {

class HBMControllerBase : public ControllerBase {
 public:
  void init() override;
  void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override;
  void tick() override;

 protected:
  enum class SlotType : int { ColumnBus = 0, RowBus = 1 };

  struct IssuedCommand {
    SlotType slot;
    int command = -1;
    AddrVec_t addr_vec;
    Clk_t clk = -1;
  };

  HBMControllerBase(const ConfigNode& config, Implementation* parent)
      : ControllerBase(config, parent) {
  }

  virtual bool slot_matches(const Request& req, SlotType slot) const;

  void hbm_tick_prologue();
  void hbm_tick_epilogue();
  std::optional<IssuedCommand> try_issue_slot(SlotType slot);

  // 2026-12-09 (FlashGPU R2 port, PerBank refresh): refpb_act_gate = the PR #3 rule that holds back
  // every row opening in the refresh scope while a REFpb waits. Default off: GDDR7 has no BankGroup
  // level, so the scope is the whole channel and one waiting REFpb stopped ACT on all 16 banks
  // (dot probe 491,762 vs 401,082 cycles with it off, NoRefresh 398,987). JESD239F asks only for the
  // ACT->REFpb / REFpb->ACT spacings, which the DRAM timing constraints already enforce.
  bool m_refpb_act_gate = false;
  // Starvation guard: while some waiting REFpb's bank was last refreshed more than
  // refpb_guard_trefi x nREFI ago, the gate above is on regardless (JESD239F 6.12.2: at most
  // 9 x tREFI between refreshes of one bank; default 8 leaves one tREFI). 0 turns the guard off.
  int m_refpb_guard_trefi = 8;
  Clk_t m_refpb_guard_interval = 0;     // m_refpb_guard_trefi * nREFI, 0 = off
  bool m_refpb_guard_on = false;        // this cycle
  std::map<std::vector<int>, Clk_t> m_refpb_last_issue;  // bank (addr_vec up to Bank) -> last REFpb clk
  std::vector<int> refpb_bank_key(const AddrVec_t& addr_vec) const;
  Clk_t refpb_last_issue(const AddrVec_t& addr_vec) const;
  bool refpb_pending() const;
  enum class DiagState : int { None = 0, RefpbPending = 1, PostRefpb = 2 };
  DiagState m_diag_state = DiagState::None;
  int m_diag_nrrefd = 0;                // nRREFD (REFpb -> ACT, channel) when the spec has it
  Clk_t m_diag_last_refpb_clk = -1;
  std::deque<Clk_t> m_diag_prio_enq;    // enqueue clock of each m_priority_buffer entry (FIFO)
  static constexpr int kDiagWaitBin = 8, kDiagWaitBins = 33;  // 8 tCK bins, last = >= 256
  size_t s_diag_refpb_issued = 0, s_diag_refpb_wait_sum = 0;
  size_t s_diag_refab_issued = 0, s_diag_refab_wait_sum = 0;
  std::array<size_t, kDiagWaitBins> s_diag_refpb_wait_hist{};
  size_t s_diag_refpb_pending_cycles = 0, s_diag_post_refpb_cycles = 0;
  size_t s_diag_col_total = 0, s_diag_col_in_pending = 0, s_diag_col_in_post = 0;
  size_t s_diag_act_total = 0, s_diag_act_in_pending = 0, s_diag_act_in_post = 0;
  size_t s_diag_act_gate_blocked_cycles = 0;
  size_t s_diag_refpb_guard_cycles = 0;          // cycles the starvation guard held the gate on
  size_t s_diag_refpb_max_wait = 0;              // longest enqueue -> issue wait of one REFpb
  size_t s_diag_refpb_max_interval = 0;          // longest gap between two REFpb of one bank (first from clk 0)
};

}  // namespace Ramulator

#endif  // RAMULATOR_CONTROLLER_IMPL_HBM_CONTROLLER_BASE_H
