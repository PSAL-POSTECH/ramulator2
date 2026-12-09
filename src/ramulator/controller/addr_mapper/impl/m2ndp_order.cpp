// M2NDPOrder (2026-11-14): the intra-channel address split of the M2NDP (NDP) side's Ramulator2 wrapper,
// m2ndp-detour-sbfix extern/ramulator/Ramulator.cc decode_addr_vec(), as an address mapper a gpgpu-sim host can
// select in its yaml. Above the transaction offset, low to high:
//   column low (col_low_bits, default 2) | bank-group lsb | column high | rank | bank-group high | bank | row
// The NDP wrapper takes the channel bits out between the low column and the bank-group lsb; here the channel is
// already out of intra_channel_addr (CacheLineInterleave with interleave_bits = col_low_bits puts it there), so the
// remaining bits line up with the NDP split bit for bit. One difference is kept on purpose: the NDP wrapper takes
// the row's top 8 bits from 20 bits further up (its pool layout); here the row is contiguous, which is the same for
// every address below 1 GiB of channel-local space.
// Purpose: the iso-NDP comparison (FlashGPU B2 vs M2NDP) -- same DRAM bank/bank-group placement as the NDP side.
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#include "ramulator/controller/addr_mapper/i_addr_mapper.h"
#include "ramulator/controller/addr_mapper/addr_mapper_base.h"

namespace Ramulator {

namespace {
long long g_m2ndp_order_trace_left = -1;  // RAMULATOR_ADDR_MAPPER_TRACE=N prints the first N splits
}

class M2NDPOrder : public IAddrMapper, public AddrMapperBase {
  RAMULATOR_REGISTER_IMPLEMENTATION_DERIVED(IAddrMapper, M2NDPOrder, AddrMapperBase, "M2NDPOrder")

  int m_col_low_bits = 2;
  int m_rank_lvl = -1, m_bg_lvl = -1, m_bank_lvl = -1, m_row_lvl = -1, m_col_lvl = -1;

  void init() override;
  void apply(Request& req) override;
};

void M2NDPOrder::init() {
  AddrMapperBase::init();
  RAMULATOR_PARSE_PARAM(m_col_low_bits, int, "col_low_bits").default_val(2);
  const auto& spec = *m_ctrl->m_device.m_spec;
  if (!spec.has_level("BankGroup") || !spec.has_level("Rank"))
    throw std::runtime_error(get_name() + ": needs Rank and BankGroup levels (the M2NDP split is for DDR4/DDR5)");
  m_rank_lvl = spec.get_level_id("Rank");
  m_bg_lvl = spec.get_level_id("BankGroup");
  m_bank_lvl = spec.get_level_id("Bank");
  m_row_lvl = spec.get_level_id("Row");
  m_col_lvl = m_col_idx + 1;
  if (m_addr_bits[m_bg_lvl - 1] < 1 || m_addr_bits[m_col_idx] < m_col_low_bits)
    throw std::runtime_error(get_name() + ": too few bank-group or column bits for this split");
  if (g_m2ndp_order_trace_left < 0) {
    const char* t = std::getenv("RAMULATOR_ADDR_MAPPER_TRACE");
    g_m2ndp_order_trace_left = t ? std::atoll(t) : 0;
  }
}

void M2NDPOrder::apply(Request& req) {
  req.addr_vec.resize(m_num_mapped_levels + 1, -1);
  Addr_t addr = req.intra_channel_addr >> m_tx_offset;
  const int col_bits = m_addr_bits[m_col_idx];
  const int bg_bits = m_addr_bits[m_bg_lvl - 1];
  int col = slice_lower_bits(addr, m_col_low_bits);
  int bg = slice_lower_bits(addr, 1);
  col |= slice_lower_bits(addr, col_bits - m_col_low_bits) << m_col_low_bits;
  req.addr_vec[m_rank_lvl] = slice_lower_bits(addr, m_addr_bits[m_rank_lvl - 1]);
  bg |= slice_lower_bits(addr, bg_bits - 1) << 1;
  req.addr_vec[m_bank_lvl] = slice_lower_bits(addr, m_addr_bits[m_bank_lvl - 1]);
  req.addr_vec[m_row_lvl] = slice_lower_bits(addr, m_addr_bits[m_row_lvl - 1]);
  req.addr_vec[m_bg_lvl] = bg;
  req.addr_vec[m_col_lvl] = col;
  if (g_m2ndp_order_trace_left > 0) {
    g_m2ndp_order_trace_left--;
    std::fprintf(stderr, "M2NDPOrder: ch %d intra 0x%llx rank %d bg %d bank %d row %d col %d\n", req.addr_vec[0],
                 (unsigned long long)req.intra_channel_addr, req.addr_vec[m_rank_lvl], req.addr_vec[m_bg_lvl],
                 req.addr_vec[m_bank_lvl], req.addr_vec[m_row_lvl], req.addr_vec[m_col_lvl]);
  }
}

}  // namespace Ramulator
